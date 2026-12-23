"""Контрактные тесты этапа 08: владение движением (Motion Manager).

Проверяются четыре требования спецификации motion-ownership и профильная
гонка дорожной карты этапа 08 на реальной изолированной симуляции Gazebo:
- «Состояния»: одновременные исполнение плана и Servo дают одного владельца,
  второй запрос получает русский конфликт без отложенного старта;
- «Режимы»: plan_only не двигает робота, execute отклоняет устаревший план
  после смещения робота, замены инструмента или изменения сцены;
- «Servo»: JointJog/Twist/Pose реально двигают привод, потеря свежих команд
  запускает STOPPING с подтверждением останова, запоздалый пакет отклоняется;
- «Единый вход»: в LOCKED прямая публикация в контроллер/action недоступна,
  реальный счётчик команд привода не растёт, суставы не смещаются;
- профиль 08: гонка Servo, последовательности и внешнего action — один
  владелец, обхода и отложенного старта нет.

Профиль Motion Manager включается явно (motion_manager:=true), привод и
контроллер работают в отдельном ROS_DOMAIN_ID, публичный граф изолирован.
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
    root = tmp_path_factory.mktemp("motion_ownership_ws")
    workdir = root / "workdir"
    home = root / "home"
    workdir.mkdir()
    home.mkdir()
    workspace_install = REPO / "install"
    required = [
        workspace_install / "setup.bash",
        workspace_install / "iiwa_bringup" / "share" / "iiwa_bringup" / "launch" / "iiwa.launch.py",
        workspace_install / "iiwa_planning" / "lib" / "iiwa_planning" / "motion_manager",
        workspace_install / "iiwa_planning" / "lib" / "iiwa_planning" / "motion_domain_bridge",
        workspace_install / "iiwa_msgs" / "lib" / "python3.12" / "site-packages" / "iiwa_msgs" / "srv" / "_submit_motion.py",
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
    partition = f"iiwa7_stage08_{suffix}"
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
    """Запущенная изолированная симуляция с явно включённым Motion Manager."""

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
def motion_session(
    installed_workspace: InstalledWorkspace,
    tmp_path_factory: pytest.TempPathFactory,
):
    """Одна изолированная симуляция с явным motion_manager:=true."""
    tmp = tmp_path_factory.mktemp("motion_ownership_session")
    setting = _write_setting(installed_workspace, tmp / "setting.yaml")
    _env, _public_domain, drive_domain, _partition = _session_env(installed_workspace)
    # Передаём уже выбранные домен и partition в сессию, чтобы очистка
    # отслеживала именно запущенные процессы.
    session = MotionSession.__new__(MotionSession)
    session.ws = installed_workspace
    session.setting = setting
    session.timeout = 25.0
    session.log_path = tmp / "launch.log"
    session.env = _env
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
wait_until(lambda: motion_status().revision > 0, 30.0)
st = motion_status()
assert st.tool_fingerprint, f"Не вычислен отпечаток инструмента: {st}"
plan_client = node.create_client(PlanMotion, "/planning/plan")
scene_client = node.create_client(GetSceneSnapshot, "/planning/scene_snapshot")
status_client = node.create_client(GetMotionStatus, "/motion/status")
assert plan_client.wait_for_service(timeout_sec=20.0), "Нет сервиса /planning/plan"
assert scene_client.wait_for_service(timeout_sec=20.0), "Нет сервиса /planning/scene_snapshot"
assert status_client.wait_for_service(timeout_sec=20.0), "Нет сервиса /motion/status"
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
import re
import threading
import time
import uuid

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from action_msgs.msg import GoalStatus
from control_msgs.msg import JointJog
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose, PoseStamped, TwistStamped
from moveit_msgs.msg import RobotTrajectory
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from sensor_msgs.msg import JointState
from std_msgs.msg import Header
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from iiwa_msgs.action import MoveToJoints, MoveToPose
from iiwa_msgs.msg import (
    MotionGoal,
    MotionRequest,
    MotionStatus,
    PlanCandidate,
    PlanRecord,
    PlanningGoal,
    PlanRequest,
    ServoCommand,
    SimulationStatus,
)
from iiwa_msgs.srv import (
    ComputeFK,
    ControlMotion,
    CreateSceneObject,
    DeleteSceneObject,
    GetMotionStatus,
    GetSceneSnapshot,
    GetSimulationStatus,
    ListMotionTasks,
    ManagePlan,
    PlanMotion,
    StartServo,
    SubmitMotion,
)

CYRILLIC = re.compile(r"[А-Яа-яЁё]")
JOINTS = [f"joint{i}" for i in range(1, 8)]


def has_cyrillic(text):
    return bool(CYRILLIC.search(text or ""))


rclpy.init()
node = Node("stage08_motion_probe")
executor = MultiThreadedExecutor(num_threads=8)
executor.add_node(node)


def __spin_executor():
    try:
        executor.spin()
    except Exception:
        pass


__exec_thread = threading.Thread(target=__spin_executor, daemon=True)
__exec_thread.start()


def __probe_finish():
    try:
        executor.shutdown()
    except Exception:
        pass
    try:
        __exec_thread.join(timeout=2.0)
    except Exception:
        pass
    try:
        node.destroy_node()
    except Exception:
        pass
    try:
        rclpy.shutdown()
    except Exception:
        pass

_services = {}
_actions = {}
_joint_lock = threading.Lock()
_latest_joints = None
_latest_velocities = []
_joint_wall = 0.0
_joint_seq = 0
_state_lock = threading.Lock()
_status_history = []
_status_timeline = []
_stop_feedback = []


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


node.create_subscription(JointState, "/joint_states", _on_joint_state, 10)
status_pub = node.create_publisher(ServoCommand, "/motion/servo_command", 10)
joint_jog_pub = node.create_publisher(JointJog, "/servo_node/delta_joint_cmds", 10)
twist_pub = node.create_publisher(TwistStamped, "/servo_node/delta_twist_cmds", 10)
pose_pub = node.create_publisher(PoseStamped, "/servo_node/pose_target_cmds", 10)
direct_jtc_pub = node.create_publisher(
    JointTrajectory, "/iiwa_arm_controller/joint_trajectory", 10
)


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
        })


def _on_stop_feedback(msg):
    with _state_lock:
        _stop_feedback.append(msg)


node.create_subscription(MotionStatus, "/motion/state", _on_status, 10)
node.create_subscription(
    __import__("iiwa_msgs.msg", fromlist=["StopFeedback"]).StopFeedback,
    "/motion/stop_feedback",
    _on_stop_feedback,
    10,
)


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


def wait_until(condition, timeout=30.0, step=0.05, message="условие"):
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


def control(operation, reason=""):
    request = ControlMotion.Request()
    request.operation = operation
    request.reason = reason
    return call_service(ControlMotion, "/motion/control", request)


def reset_idle_unlocked(timeout=20.0):
    if not wait_until(
        lambda: motion_status().state not in ("PLANNING", "STOPPING"), timeout, message="конец перехода"
    ):
        pass
    st = motion_status()
    if st.state == "FAULT":
        control("reset_fault", "подготовка теста")
    st = motion_status()
    if st.locked or st.state == "LOCKED":
        res = control("unlock", "подготовка теста")
        assert res.success, res.message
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


def make_request(mode, goal_type="joints", joints_target=None, pipeline="pilz_industrial_motion_planner", planner_id="PTP", speed=0.8, planning_time=3.0, timeout=15.0, plan_id="", source="test"):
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
    request = make_request(
        "plan_only", "joints", joints_target=target, speed=speed, source=source
    )
    response = submit_motion(request)
    return response


def execute_plan(plan_id, source="test", expected_tool=""):
    request = make_request("execute", plan_id=plan_id, source=source)
    request.expected_tool_fingerprint = expected_tool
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


def call_action(action_type, name, goal, timeout=60.0):
    client = _actions.get(name)
    if client is None:
        client = ActionClient(node, action_type, name)
        _actions[name] = client
    if not client.wait_for_server(timeout_sec=15.0):
        return {"accepted": False, "error": "ACTION_SERVER_UNAVAILABLE"}, None
    send_future = client.send_goal_async(goal)
    deadline = time.monotonic() + 15.0
    while not send_future.done() and time.monotonic() < deadline:
        time.sleep(0.01)
    if not send_future.done() or send_future.result() is None:
        return {"accepted": False, "error": "GOAL_SEND_TIMEOUT"}, None
    handle = send_future.result()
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


def set_manager_parameter(name, string_value):
    request = SetParameters.Request()
    param = Parameter()
    param.name = name
    param.value = ParameterValue(
        type=ParameterType.PARAMETER_STRING, string_value=str(string_value)
    )
    request.parameters = [param]
    return call_service(SetParameters, "/motion_manager/set_parameters", request)


def wait_scene_consistent(timeout=20.0):
    def check():
        resp = call_service(GetSimulationStatus, "/simulation/status", GetSimulationStatus.Request())
        return resp.success and resp.status.consistent and not resp.status.stale
    return wait_until(check, timeout, step=0.2, message="согласованность сцены")


def joint_drift(before, after):
    return max(abs(a - b) for a, b in zip(before, after))


def wait_joints(timeout=15.0):
    wait_until(lambda: joints() is not None, timeout, message="сообщения /joint_states")
    return joints()


def wait_joints_stable(
    timeout=15.0,
    drift_tol=0.0002,
    velocity_tol=0.0005,
    window=1.5,
):
    # Ждёт реального успокоения: и по дрейфу положений, и по скоростям
    # /joint_states, причём только на свежих сообщениях, а не на устаревшем кэше.
    wait_joints(timeout)
    deadline = time.monotonic() + timeout
    stable_since = None
    prev = None
    while time.monotonic() < deadline:
        time.sleep(0.1)
        now = time.monotonic()
        with _joint_lock:
            cur = list(_latest_joints) if _latest_joints is not None else None
            velocities = list(_latest_velocities)
            last_wall = _joint_wall
            seq = _joint_seq
        if cur is None or len(cur) < 7:
            stable_since = None
            prev = None
            continue
        fresh = (now - last_wall) <= 1.5 and seq > 0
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
"""


def _run_probe(session: MotionSession, code: str, timeout: int = 140) -> dict:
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


def test_modes_plan_only_execute_and_stale_plan(motion_session: MotionSession) -> None:
    """«Режимы»: plan_only без движения; execute отклоняет устаревший план."""
    data = _run_probe(
        motion_session,
        r"""
reset_idle_unlocked()
assert wait_scene_consistent(20.0), "Сцена не согласована"
spin_until = lambda cond, t=30.0: wait_until(cond, t)
q0 = wait_joints()
assert q0 is not None and len(q0) == 7
st0 = motion_status()
drive0 = int(st0.drive_command_count)

# 1. plan_only не двигает робота и не отправляет команды на привод.
target = list(q0)
target[0] = min(2.5, max(-2.5, q0[0] + 0.12))
target[2] = min(2.5, max(-2.5, q0[2] - 0.08))
plan_resp = plan_only_joints(target, speed=0.8)
assert plan_resp.success, f"plan_only не выполнен: {plan_resp.code} {plan_resp.message}"
assert plan_resp.state == "READY", plan_resp.state
assert plan_resp.plan_id, "Не выдан plan_id"
st_ready = motion_status()
assert st_ready.state == "READY" and st_ready.mode == "plan_only", st_ready
assert st_ready.plan_id == plan_resp.plan_id
q_after_plan = joints()
drift_plan = joint_drift(q0, q_after_plan)
assert drift_plan < 0.002, f"plan_only сместил суставы на {drift_plan}"
st_after_plan = motion_status()
assert int(st_after_plan.drive_command_count) == drive0, (
    f"plan_only отправил команды приводу: {drive0} -> {st_after_plan.drive_command_count}"
)
assert has_cyrillic(plan_resp.message), plan_resp.message

# Сохранённый план содержит старт, снимок сцены и отпечаток инструмента.
plan_get = call_service(ManagePlan, "/motion/plans", _manage_plan_request("get", plan_resp.plan_id))
assert plan_get.success, plan_get.message
saved = plan_get.plan
assert len(saved.start_joints) == 7
assert saved.tool_fingerprint == st_ready.tool_fingerprint and saved.tool_fingerprint
assert saved.revision == st_ready.revision and saved.epoch == st_ready.epoch
assert len(saved.scene_snapshot.world.collision_objects) >= 0

# 2. Исполнение сохранённого плана действительно двигает робота и счётчик привода.
exec_resp = execute_plan(plan_resp.plan_id)
assert exec_resp.success, f"execute отклонён: {exec_resp.code} {exec_resp.message}"
assert exec_resp.state == "IDLE", exec_resp.state
wait_joints_stable()
q_after_exec = joints()
assert joint_drift(q_after_exec, target) < 0.05, (
    f"execute не достиг цели: {q_after_exec} vs {target}"
)
st_exec = motion_status()
assert int(st_exec.drive_command_count) > drive0, (
    "Счётчик принятых приводом команд не вырос после реального движения"
)
drive_after_motion = int(st_exec.drive_command_count)

# 3. После plan_only робот смещён другим движением -> execute старого плана отклонён.
q_before_shift = joints()
shift_target = list(q_before_shift)
shift_target[0] = min(2.5, max(-2.5, q_before_shift[0] - 0.06))
shift_plan = plan_only_joints(shift_target, speed=0.8)
assert shift_plan.success, shift_plan.message
# Переносим старт плана в прошлое смещением робота: используем ранее выполненный план
# как устаревший после реального смещения текущего состояния.
stale_target = list(q_before_shift)
stale_target[1] = min(1.8, max(-1.8, q_before_shift[1] + 0.05))
stale_plan = plan_only_joints(stale_target, speed=0.8)
assert stale_plan.success, stale_plan.message

# Реально смещаем робота исполнением другого плана.
move_plan = plan_only_joints(stale_target, speed=0.8)
# В READY можно запустить execute сохранённого shift_plan (он построен от q_before_shift).
shift_exec = execute_plan(shift_plan.plan_id)
assert shift_exec.success, f"Смещение не выполнено: {shift_exec.code} {shift_exec.message}"
wait_joints_stable()
q_shifted = joints()
assert joint_drift(q_before_shift, q_shifted) > 0.02, "Робот реально не сместился"

# Старый stale_plan построен от q_before_shift -> старт изменился.
# Пересоздадим его до смещения невозможно, поэтому проверяем план, построенный до shift_exec:
# shift_plan уже исполнен; для проверки создаём план от q_shifted и смещаем обратно.
pre_stale = plan_only_joints(stale_target, speed=0.8)
assert pre_stale.success, pre_stale.message
back_target = list(q_shifted)
back_target[1] = max(-1.8, min(1.8, q_shifted[1] - 0.05))
back_plan = plan_only_joints(back_target, speed=0.8)
assert back_plan.success, back_plan.message
back_exec = execute_plan(back_plan.plan_id)
# state READY: execute допускается; если предыдущий pre_stale plan перезаписал READY,
# это не влияет на хранилище.
assert back_exec.success, f"Обратное смещение не выполнено: {back_exec.code} {back_exec.message}"
wait_joints_stable()
q_now = joints()
before_drift = joints()
drive_before_stale = int(motion_status().drive_command_count)
stale_resp = execute_plan(pre_stale.plan_id)
assert not stale_resp.success, "Устаревший план не должен исполняться"
assert stale_resp.code == "STALE_PLAN_START_STATE", stale_resp.code
assert has_cyrillic(stale_resp.message), stale_resp.message
after_drift = joints()
assert joint_drift(before_drift, after_drift) < 0.01, "Отклонённый план сдвинул робота"
assert int(motion_status().drive_command_count) == drive_before_stale, (
    "Отклонённый устаревший план отправил команды приводу"
)

# 4. Замена инструмента/конфигурации после plan_only -> execute отклонён.
reset_idle_unlocked()
q_tool = joints()
tool_target = list(q_tool)
tool_target[0] = min(2.5, max(-2.5, q_tool[0] + 0.08))
tool_plan = plan_only_joints(tool_target, speed=0.8)
assert tool_plan.success, tool_plan.message
old_fp = motion_status().tool_fingerprint
try:
    set_manager_parameter("tool_name", "none")
    assert wait_until(lambda: motion_status().tool_fingerprint != old_fp, 10.0, message="смена инструмента")
    tool_resp = execute_plan(tool_plan.plan_id)
    assert not tool_resp.success, "План с заменённым инструментом не должен исполняться"
    assert tool_resp.code == "STALE_PLAN_TOOL", tool_resp.code
    assert has_cyrillic(tool_resp.message), tool_resp.message
    assert joint_drift(joints(), q_tool) < 0.01, "Отклонённый план по инструменту сдвинул робота"
finally:
    set_manager_parameter("tool_name", "patron")
    wait_until(lambda: motion_status().tool_fingerprint == old_fp, 10.0, message="возврат инструмента")

# 5. Изменение сцены (ревизия) после plan_only -> execute отклонён.
reset_idle_unlocked()
q_scene = joints()
scene_target = list(q_scene)
scene_target[0] = min(2.5, max(-2.5, q_scene[0] + 0.07))
scene_plan = plan_only_joints(scene_target, speed=0.8)
assert scene_plan.success, scene_plan.message
create_req = CreateSceneObject.Request()
create_req.object.id = "stage08_box"
create_req.object.shape = "box"
create_req.object.pose = Pose()
create_req.object.pose.position.x = 1.3
create_req.object.pose.position.y = 1.3
create_req.object.pose.position.z = 1.0
create_req.object.pose.orientation.w = 1.0
create_req.object.dimensions.x = 0.05
create_req.object.dimensions.y = 0.05
create_req.object.dimensions.z = 0.05
create_req.object.is_static = False
created = call_service(CreateSceneObject, "/scene/create_object", create_req, timeout=45.0)
assert created.success, f"Не удалось изменить сцену: {created.code} {created.message}"
def scene_changed():
    snap = call_service(GetSceneSnapshot, "/planning/scene_snapshot", GetSceneSnapshot.Request())
    return snap.success and int(snap.revision) != int(scene_plan.plan.revision)
assert wait_until(scene_changed, 15.0, message="новая ревизия сцены")
scene_resp = execute_plan(scene_plan.plan_id)
assert not scene_resp.success, "План с изменённой сценой не должен исполняться"
assert scene_resp.code == "STALE_PLAN_SCENE", scene_resp.code
assert has_cyrillic(scene_resp.message), scene_resp.message
assert joint_drift(joints(), q_scene) < 0.01, "Отклонённый план по сцене сдвинул робота"
delete_req = DeleteSceneObject.Request()
delete_req.id = "stage08_box"
call_service(DeleteSceneObject, "/scene/delete_object", delete_req, timeout=45.0)

print(json.dumps({
    "modes": "ok",
    "plan_drift": drift_plan,
    "drive_after_motion": drive_after_motion,
    "authorized_counter_grew": drive_after_motion > drive0,
    "stale_code": stale_resp.code,
    "tool_code": tool_resp.code,
    "scene_code": scene_resp.code,
}, ensure_ascii=False))
""",
        timeout=220,
    )
    assert data["modes"] == "ok"
    assert data["authorized_counter_grew"]


def test_scene_objects_stay_visible_in_moveit_with_motion_manager(
    motion_session: MotionSession,
) -> None:
    """Объекты сцены и стол согласованы с MoveIt при включённом Motion Manager."""
    data = _run_probe(
        motion_session,
        r"""
from iiwa_msgs.srv import GetScene
from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene

assert wait_scene_consistent(20.0), "Сцена не согласована"
scene_resp = call_service(GetScene, "/scene/get_scene", GetScene.Request())
scene_ids = [str(item.id) for item in scene_resp.snapshot.objects]
expected = {"barrier_1", "column_1", "collaborative_robot_table", "d455_top"}
assert {"barrier_1", "column_1"} <= set(scene_ids), scene_ids

planning_ids = []
for _ in range(5):
    request = GetPlanningScene.Request()
    request.components = PlanningSceneComponents(components=0xffffffff)
    response = call_service(GetPlanningScene, "/get_planning_scene", request)
    ids = [str(item.id) for item in response.scene.world.collision_objects]
    planning_ids.append(ids)
    assert expected <= set(ids), ids

snapshot_resp = call_service(
    GetSceneSnapshot, "/planning/scene_snapshot", GetSceneSnapshot.Request()
)
assert snapshot_resp.success, (snapshot_resp.code, snapshot_resp.message)
snapshot_ids = [str(item.id) for item in snapshot_resp.scene.world.collision_objects]
assert expected <= set(snapshot_ids), snapshot_ids
print(json.dumps({
    "scene_ids": scene_ids,
    "planning_ids": planning_ids,
    "snapshot_ids": snapshot_ids,
}, ensure_ascii=False))
""",
        timeout=90,
    )
    assert "barrier_1" in data["scene_ids"] and "column_1" in data["scene_ids"]
    assert all("collaborative_robot_table" in ids for ids in data["planning_ids"])
    assert "barrier_1" in data["snapshot_ids"]


def test_unified_goal_types_relative_pose_named(motion_session: MotionSession) -> None:
    """Единый вход Motion Manager принимает relative, pose и named цели."""
    data = _run_probe(
        motion_session,
        r"""
reset_idle_unlocked()
assert wait_scene_consistent(20.0)
q0 = wait_joints()
fk_resp = call_service(
    ComputeFK, "/planning/forward_kinematics",
    ComputeFK.Request(
        joint_positions=[float(v) for v in q0],
        link_name="tcp",
        frame_id="world",
        check_collisions=False,
    ),
)
assert fk_resp.success, fk_resp.message
pose = fk_resp.pose.pose
pose.position.x += 0.02

pose_req = make_request(
    "plan_only", "pose",
    pipeline="ompl", planner_id="RRTConnect",
    speed=0.8, planning_time=3.0, source="test:pose",
)
pose_req.goal.pose.header.frame_id = "world"
pose_req.goal.pose.pose = pose
pose_resp = submit_motion(pose_req)
assert pose_resp.success, f"pose отклонён: {pose_resp.code} {pose_resp.message}"
assert pose_resp.state == "READY", pose_resp.state

relative_req = make_request(
    "plan_only", "relative",
    pipeline="ompl", planner_id="RRTConnect",
    speed=0.8, planning_time=3.0, source="test:relative",
)
relative_req.goal.relative_pose.header.frame_id = "world"
relative_req.goal.relative_pose.pose.position.x = 0.02
relative_req.goal.relative_pose.pose.orientation.w = 1.0
relative_resp = submit_motion(relative_req)
assert relative_resp.success, f"relative отклонён: {relative_resp.code} {relative_resp.message}"
assert relative_resp.state == "READY", relative_resp.state

named_req = make_request(
    "plan_only", "named",
    pipeline="ompl", planner_id="RRTConnect",
    speed=0.8, planning_time=3.0, source="test:named",
)
named_req.goal.named_target = "home"
named_resp = submit_motion(named_req)
assert named_resp.success, f"named отклонён: {named_resp.code} {named_resp.message}"
assert named_resp.state == "READY", named_resp.state
assert joint_drift(q0, joints()) < 0.01, "plan_only по разным целям сдвинул робота"
assert not motion_status().servo_active

print(json.dumps({
    "goal_types": "ok",
    "pose_plan": pose_resp.plan_id,
    "relative_plan": relative_resp.plan_id,
    "named_plan": named_resp.plan_id,
}, ensure_ascii=False))
""",
        timeout=120,
    )
    assert data["goal_types"] == "ok"


def test_servo_moves_timeout_stop_and_stale_packet(motion_session: MotionSession) -> None:
    """«Servo»: реальное движение, контролируемый останов и отказ старого пакета."""
    data = _run_probe(
        motion_session,
        r"""
reset_idle_unlocked()
assert wait_scene_consistent(20.0)
q0 = wait_joints()
start = start_servo("servo-main", timeout=1.2, source="test")
assert start.success, f"StartServo отклонён: {start.code} {start.message}"
assert start.status.state == "SERVO"
service_request = start.status.servo_stream_id
assert service_request == "servo-main"

sequence = 0
t0 = time.monotonic()
q_moved = None
while time.monotonic() - t0 < 3.5:
    sequence += 1
    send_servo_joint_jog("servo-main", sequence, velocity=0.7, ttl=0.8)
    time.sleep(0.05)
    q_cur = joints()
    if q_cur is not None and abs(q_cur[0] - q0[0]) > 0.03:
        q_moved = q_cur
        break
assert q_moved is not None, f"Servo JointJog не сдвинул сустав: {joints()}"
q_moved = joints()
st_moving = motion_status()
assert st_moving.state == "SERVO", st_moving.state
drive_moving = int(st_moving.drive_command_count)
assert drive_moving > int(start.status.drive_command_count), "Servo не отправил команды приводу"

# Twist и Pose также принимаются единым входом Servo (переключение типа).
twist_cmd = TwistStamped()
twist_cmd.header.frame_id = "base_link"
twist_cmd.twist.linear.x = 0.05
twist_cmd.twist.linear.y = 0.0
twist_cmd.twist.linear.z = 0.0
twist_cmd.twist.angular.x = 0.0
twist_cmd.twist.angular.y = 0.0
twist_cmd.twist.angular.z = 0.0
pose_cmd = PoseStamped()
pose_cmd.header.frame_id = "world"
pose_cmd.pose.position.x = 0.25
pose_cmd.pose.position.y = 0.0
pose_cmd.pose.position.z = 0.79
pose_cmd.pose.orientation.z = 1.0
pose_cmd.pose.orientation.w = 0.0
for _ in range(4):
    twist_cmd.header.stamp = node.get_clock().now().to_msg()
    twist_pub.publish(twist_cmd)
    time.sleep(0.06)
st_twist = motion_status()
assert st_twist.state == "SERVO" and st_twist.code in ("SERVO_ACTIVE", "OK"), (
    f"Twist отклонён: {st_twist.code} {st_twist.message}"
)
for _ in range(4):
    pose_cmd.header.stamp = node.get_clock().now().to_msg()
    pose_pub.publish(pose_cmd)
    time.sleep(0.06)
st_pose = motion_status()
assert st_pose.state == "SERVO" and st_pose.code in ("SERVO_ACTIVE", "OK"), (
    f"Pose отклонён: {st_pose.code} {st_pose.message}"
)

# Прекращаем свежие команды: должен начаться STOPPING с подтверждением.
last_drive_before_stop = int(motion_status().drive_command_count)
seen_stopping = False
stopping_status = None
deadline = time.monotonic() + 10.0
while time.monotonic() < deadline:
    st = motion_status()
    if st.state == "STOPPING":
        seen_stopping = True
        stopping_status = st
    if seen_stopping and st.state in ("IDLE", "LOCKED", "FAULT") and st.stop_confirmed:
        break
    time.sleep(0.05)
st_stopped = motion_status()
assert seen_stopping, "Состояние STOPPING не наблюдалось при потере свежих команд Servo"
assert st_stopped.state == "IDLE", (st_stopped.state, st_stopped.code, st_stopped.message)
assert st_stopped.code == "STOPPED", st_stopped.code
assert st_stopped.stop_confirmed, "Останов не подтверждён обратной связью"
assert has_cyrillic(st_stopped.message), st_stopped.message
q_stop = joints()
drive_after_stop = int(st_stopped.drive_command_count)
assert drive_after_stop > last_drive_before_stop, "Останов не подал удерживающую команду приводу"

# После подтверждения привода суставы остаются неподвижными.
time.sleep(1.0)
q_settled = joints()
assert joint_drift(q_stop, q_settled) < 0.01, (
    f"Привод продолжает движение после останова: {joint_drift(q_stop, q_settled)}"
)
# Запоздалый пакет старого потока отклоняется и не возобновляет движение.
send_servo_joint_jog("servo-main", sequence + 1, velocity=0.7, ttl=0.8)
time.sleep(0.7)
st_late = motion_status()
q_late = joints()
assert st_late.state == "IDLE", f"Запоздалый пакет возобновил Servo: {st_late.state}"
assert st_late.code == "SERVO_STALE_COMMAND", (st_late.code, st_late.message)
assert has_cyrillic(st_late.message), st_late.message
assert joint_drift(q_settled, q_late) < 0.005, "Запоздалый пакет сдвинул робота"
assert int(st_late.drive_command_count) == int(drive_after_stop), (
    "Отклонённый запоздалый пакет увеличил счётчик команд привода"
)

# Ветвь stop_and_lock из Servo: STOPPING -> LOCKED, старый пакет отклоняется.
assert start_servo("servo-lock", timeout=1.2, source="test").success
q_lock0 = joints()
seq2 = 0
t0 = time.monotonic()
while time.monotonic() - t0 < 2.5:
    seq2 += 1
    send_servo_joint_jog("servo-lock", seq2, velocity=0.5, ttl=0.8)
    time.sleep(0.05)
    q_now = joints()
    if joint_drift(q_lock0, q_now) > 0.01:
        break
res_stop_lock = control("stop_and_lock", "проверка ветви stop_and_lock")
assert res_stop_lock.success, res_stop_lock.message
st_lock = motion_status()
assert st_lock.state == "LOCKED" and st_lock.locked, (st_lock.state, st_lock.message)
assert int(st_lock.drive_command_count) >= int(st_late.drive_command_count)
wait_joints_stable()
q_locked = joints()
send_servo_joint_jog("servo-lock", seq2 + 1, velocity=0.5, ttl=0.8)
time.sleep(0.6)
st_lock_late = motion_status()
assert st_lock_late.state == "LOCKED", st_lock_late.state
assert st_lock_late.code in ("MOTION_LOCKED", "SERVO_STALE_COMMAND"), st_lock_late.code
assert has_cyrillic(st_lock_late.message), st_lock_late.message
assert joint_drift(q_locked, joints()) < 0.003, "Пакет после stop_and_lock сдвинул робота"
assert control("unlock", "возврат после проверки Servo").success

print(json.dumps({
    "servo": "ok",
    "joint_delta": q_moved[0] - q0[0],
    "drive_moving": drive_moving,
    "seen_stopping": seen_stopping,
    "stop_code": st_stopped.code,
    "late_code": st_late.code,
    "locked_branch": st_lock.state,
}, ensure_ascii=False))
""",
        timeout=160,
    )
    assert data["servo"] == "ok"
    assert data["joint_delta"] != 0.0
    assert data["seen_stopping"]
    assert data["stop_code"] == "STOPPED"
    assert data["late_code"] == "SERVO_STALE_COMMAND"
    assert data["locked_branch"] == "LOCKED"


def test_unified_entry_locked_blocks_direct_controller_and_counter(
    motion_session: MotionSession,
) -> None:
    """«Единый вход»: в LOCKED прямой контроллер недоступен, счётчик не растёт."""
    data = _run_probe(
        motion_session,
        r"""
reset_idle_unlocked()
assert wait_scene_consistent(20.0)
q_start = wait_joints()
# Разрешённое движение через диспетчер: подтверждает, что счётчик привода реальный.
proof_target = list(q_start)
proof_target[0] = min(2.5, max(-2.5, q_start[0] + 0.04))
proof = submit_motion(make_request(
    "plan_and_execute", "joints", joints_target=proof_target,
    speed=1.0, source="counter-proof",
))
assert proof.success, f"Разрешённое движение не выполнено: {proof.code} {proof.message}"
assert wait_until(lambda: motion_status().state in ("IDLE", "READY"), 45.0, message="конец разрешённого движения")
wait_joints_stable()
q_settled = joints()
v_settled = joint_velocities()
st_pre = motion_status()
drive_baseline = int(st_pre.drive_command_count)
assert drive_baseline > 0, "Реальный счётчик команд привода не увеличивался"

lock_res = control("lock", "проверка единого входа")
assert lock_res.success and lock_res.status.state == "LOCKED", lock_res.message
q_before = joints()
v_before = joint_velocities()
cnt_before = int(motion_status().drive_command_count)
monitor_run = threading.Event()
monitor_samples = []
monitor_start = time.monotonic()


def monitor_joints():
    while not monitor_run.is_set():
        with _state_lock:
            latest = _status_timeline[-1] if _status_timeline else {}
        monitor_samples.append({
            "t": round(time.monotonic() - monitor_start, 3),
            "q": [round(float(x), 7) for x in (joints() or [])],
            "v": [round(float(x), 7) for x in joint_velocities()],
            "state": latest.get("state", ""),
            "code": latest.get("code", ""),
            "drive": latest.get("drive", -1),
        })
        time.sleep(0.15)


monitor_thread = threading.Thread(target=monitor_joints, daemon=True)
monitor_thread.start()

# 1. Прямая публикация в топик JTC в публичном графе не доставляется в домен привода.
direct_traj = JointTrajectory()
direct_traj.joint_names = JOINTS
point = JointTrajectoryPoint()
point.positions = [0.8, -0.5, 0.8, -1.2, 0.6, 1.0, 0.3]
point.velocities = [0.0] * 7
point.time_from_start.sec = 0
point.time_from_start.nanosec = 200000000
direct_traj.points = [point]
public_subscribers = node.count_subscribers("/iiwa_arm_controller/joint_trajectory")
for _ in range(5):
    direct_jtc_pub.publish(direct_traj)
    time.sleep(0.03)
assert public_subscribers == 0, (
    f"В публичном графе найден подписчик низкоуровневого топика JTC: {public_subscribers}"
)

# 2. Прямой action-клиент FollowJointTrajectory не находит сервер контроллера.
direct_action = ActionClient(node, FollowJointTrajectory, "/iiwa_arm_controller/follow_joint_trajectory")
has_direct_server = direct_action.wait_for_server(timeout_sec=1.0)
assert not has_direct_server, "Прямой action-сервер контроллера виден в публичном графе"

# 3. Прямая команда Servo через публичный вход отклоняется блокировкой.
send_servo_joint_jog("intruder", 1, velocity=0.5, ttl=1.0)
send_standard_joint_jog(0.5)
time.sleep(0.3)

# 4. Все высокоуровневые источники также получают русский отказ блокировки.
blocked_plan = submit_motion(make_request("plan_and_execute", "joints", joints_target=[0.2, -0.3, 0.4, -0.5, 0.3, 0.5, 0.2], speed=0.5, source="ros:test"))
assert not blocked_plan.success and blocked_plan.code == "MOTION_LOCKED", blocked_plan.code
assert has_cyrillic(blocked_plan.message), blocked_plan.message
blocked_servo = start_servo("locked-stream", timeout=1.0)
assert not blocked_servo.success and blocked_servo.code == "MOTION_LOCKED", blocked_servo.code
assert has_cyrillic(blocked_servo.message), blocked_servo.message

action_goal = MoveToJoints.Goal()
action_goal.joints = [0.2, -0.3, 0.4, -0.5, 0.3, 0.5, 0.2]
action_goal.speed = 0.5
action_goal.pipeline = "pilz_industrial_motion_planner"
action_goal.planner_id = "PTP"
action_status, action_result = call_action(MoveToJoints, "/cobot/move_to_joints", action_goal, timeout=15.0)
assert action_result is not None and not action_result.success, "Действие не отклонено блокировкой"
assert action_result.code == "MOTION_LOCKED", action_result.code
assert has_cyrillic(action_result.message), action_result.message

time.sleep(1.0)
monitor_run.set()
monitor_thread.join(timeout=1.0)
st_after = motion_status()
q_after = joints()
v_after = joint_velocities()
per_joint_drift = [abs(a - b) for a, b in zip(q_before, q_after)]
max_drift = max(per_joint_drift) if per_joint_drift else 0.0
with _state_lock:
    recent_status = [
        {
            "dt": round(item["wall"] - monitor_start, 3),
            "state": item["state"],
            "code": item["code"],
            "message": item["message"],
            "drive": item["drive"],
        }
        for item in _status_timeline
        if item["wall"] >= monitor_start - 0.5
    ]
diagnostics = {
    "q_settled": [round(float(x), 7) for x in q_settled],
    "v_settled": [round(float(x), 7) for x in v_settled],
    "q_before": [round(float(x), 7) for x in q_before],
    "v_before": [round(float(x), 7) for x in v_before],
    "q_after": [round(float(x), 7) for x in q_after],
    "v_after": [round(float(x), 7) for x in v_after],
    "drift_per_joint": [round(float(x), 7) for x in per_joint_drift],
    "max_drift": round(float(max_drift), 7),
    "max_velocity_after": round(max((abs(float(x)) for x in v_after), default=0.0), 7),
    "drive_before_lock": cnt_before,
    "drive_after_lock": int(st_after.drive_command_count),
    "public_subscribers": public_subscribers,
    "direct_action_server": has_direct_server,
    "monitor_samples": monitor_samples[-30:],
    "status_timeline": recent_status[-12:],
}
print("MOTION_OWNERSHIP_DIAGNOSTICS " + json.dumps(diagnostics, ensure_ascii=False), flush=True)
assert st_after.state == "LOCKED" and st_after.locked, st_after.state
assert int(st_after.drive_command_count) == cnt_before, (
    f"Счётчик принятых приводом команд вырос в LOCKED: {cnt_before} -> {st_after.drive_command_count}; "
    f"диагностика: {json.dumps(diagnostics, ensure_ascii=False)}"
)
assert joint_drift(q_before, q_after) < 0.002, (
    "Суставы сместились в LOCKED; диагностика: "
    + json.dumps(diagnostics, ensure_ascii=False)
)
assert has_cyrillic(st_after.message), st_after.message

unlock_res = control("unlock", "снятие блокировки")
assert unlock_res.success and unlock_res.status.state == "IDLE", unlock_res.message
print(json.dumps({
    "entry": "ok",
    "drive_baseline": drive_baseline,
    "drive_locked": int(st_after.drive_command_count),
    "public_subscribers": public_subscribers,
    "direct_action_server": has_direct_server,
    "rejection_code": blocked_plan.code,
    "diagnostics": diagnostics,
}, ensure_ascii=False))
""",
        timeout=120,
    )
    print("MOTION_OWNERSHIP_DIAGNOSTICS " + json.dumps(data.get("diagnostics", {}), ensure_ascii=False))
    assert data["entry"] == "ok"
    assert data["drive_locked"] == data["drive_baseline"]
    assert data["public_subscribers"] == 0


def test_moveit_controller_points_to_motion_manager_adapter() -> None:
    """MoveIt SimpleControllerManager направлен на высокоуровневый action Motion Manager."""
    config_dir = SRC / "iiwa_config" / "config" / "moveit"
    motion_cfg = yaml.safe_load(
        (config_dir / "moveit_controllers.yaml").read_text(encoding="utf-8")
    )
    simple = motion_cfg["moveit_simple_controller_manager"]
    names = list(simple["controller_names"])
    assert names == ["motion"], (
        "MoveItSimpleControllerManager должен подключаться к /motion/follow_joint_trajectory "
        f"через контроллер 'motion': {names}"
    )
    entry = simple["motion"]
    assert entry["type"] == "FollowJointTrajectory"
    assert entry["action_ns"] == "follow_joint_trajectory"
    assert list(entry["joints"]) == [f"joint{i}" for i in range(1, 8)]
    assert entry.get("default") is True

    direct_path = config_dir / "moveit_controllers_direct.yaml"
    assert direct_path.is_file(), (
        "Для профиля без Motion Manager нужен отдельный moveit_controllers_direct.yaml"
    )
    direct_cfg = yaml.safe_load(direct_path.read_text(encoding="utf-8"))
    direct_simple = direct_cfg["moveit_simple_controller_manager"]
    assert "iiwa_arm_controller" in list(direct_simple["controller_names"]), (
        "Прямой профиль без Motion Manager должен сохранять контроллер iiwa_arm_controller"
    )
    assert direct_simple["iiwa_arm_controller"]["action_ns"] == "follow_joint_trajectory"


def test_moveit_follow_joint_trajectory_adapter_moves_and_respects_lock(
    motion_session: MotionSession,
) -> None:
    """MoveIt /move_action и /execute_trajectory исполняются через Motion Manager и уважают LOCKED."""
    data = _run_probe(
        motion_session,
        r"""
from moveit_msgs.action import MoveGroup, ExecuteTrajectory
from moveit_msgs.msg import Constraints, JointConstraint


def target_from(q, delta=0.06):
    target = list(q)
    step = delta if q[0] <= 2.4 else -delta
    target[0] = max(-2.8, min(2.8, q[0] + step))
    return target


def wait_idle(timeout=40.0):
    assert wait_until(
        lambda: motion_status().state in ("IDLE", "READY"),
        timeout,
        message="IDLE после движения через MoveIt",
    ), (motion_status().state, motion_status().code, motion_status().message)


def move_group_goal(q_target, plan_only=False, timeout=60.0):
    goal = MoveGroup.Goal()
    goal.request.group_name = "iiwa_arm"
    goal.request.num_planning_attempts = 1
    goal.request.allowed_planning_time = 5.0
    goal.request.max_velocity_scaling_factor = 0.3
    goal.request.max_acceleration_scaling_factor = 0.2
    goal.request.pipeline_id = "pilz_industrial_motion_planner"
    goal.request.planner_id = "PTP"
    constraints = Constraints()
    for name, value in zip(JOINTS, q_target):
        constraints.joint_constraints.append(
            JointConstraint(
                joint_name=name,
                position=float(value),
                tolerance_above=1e-3,
                tolerance_below=1e-3,
                weight=1.0,
            )
        )
    goal.request.goal_constraints = [constraints]
    goal.planning_options.plan_only = bool(plan_only)
    return call_action(MoveGroup, "/move_action", goal, timeout=timeout)


reset_idle_unlocked()
assert wait_scene_consistent(20.0), "Сцена не согласована"

adapter = ActionClient(node, FollowJointTrajectory, "/motion/follow_joint_trajectory")
assert adapter.wait_for_server(timeout_sec=10.0), (
    "Нет action-сервера /motion/follow_joint_trajectory, MoveIt не сможет исполнять план"
)
direct = ActionClient(node, FollowJointTrajectory, "/iiwa_arm_controller/follow_joint_trajectory")
assert not direct.wait_for_server(timeout_sec=1.0), "Прямой action-сервер контроллера виден публично"
assert node.count_subscribers("/iiwa_arm_controller/joint_trajectory") == 0

q0 = wait_joints_stable()
drive0 = int(motion_status().drive_command_count)
target1 = target_from(q0)

# 1. /move_action (Plan & Execute в RViz MotionPlanning) реально двигает робота.
transport, result = move_group_goal(target1)
assert transport.get("accepted"), f"Цель /move_action не принята: {transport}"
assert result is not None, f"/move_action не вернул результат: {transport}"
assert int(result.error_code.val) == 1, (
    f"/move_action завершился ошибкой {result.error_code.val}"
)
wait_idle()
q1 = wait_joints_stable()
drive1 = int(motion_status().drive_command_count)
assert drive1 > drive0, f"Счётчик команд привода не вырос: {drive0} -> {drive1}"
assert abs(q1[0] - target1[0]) < 0.08, (q1[0], target1[0])

# 2. /execute_trajectory с планом MoveIt (Execute в RViz) тоже идёт через Motion Manager.
target2 = target_from(q1, delta=-0.05)
transport_plan, plan_result = move_group_goal(target2, plan_only=True)
assert transport_plan.get("accepted") and plan_result is not None, (
    transport_plan,
    plan_result,
)
assert int(plan_result.error_code.val) == 1, (
    f"Планирование MoveIt не выполнено: {plan_result.error_code.val}"
)
assert len(plan_result.planned_trajectory.joint_trajectory.points) >= 2
drive_plan = int(motion_status().drive_command_count)
ex_goal = ExecuteTrajectory.Goal()
ex_goal.trajectory = plan_result.planned_trajectory
transport_ex, result_ex = call_action(
    ExecuteTrajectory, "/execute_trajectory", ex_goal, timeout=60.0
)
assert transport_ex.get("accepted"), f"Цель /execute_trajectory не принята: {transport_ex}"
assert result_ex is not None and int(result_ex.error_code.val) == 1, (
    f"/execute_trajectory завершился ошибкой: {getattr(result_ex, 'error_code', None)}"
)
wait_idle()
q2 = wait_joints_stable()
drive2 = int(motion_status().drive_command_count)
assert drive2 > drive_plan, (
    f"Исполнение /execute_trajectory не отправило команду приводу: {drive_plan} -> {drive2}"
)
assert abs(q2[0] - target2[0]) < 0.08, (q2[0], target2[0])

# 3. В LOCKED adapter отклоняет и прямой вызов, и MoveIt, без движения и роста счётчика.
lock_res = control("lock", "проверка блокировки MoveIt")
assert lock_res.success and lock_res.status.state == "LOCKED"
q_locked = joints()
drive_locked = int(motion_status().drive_command_count)
adapter_goal = FollowJointTrajectory.Goal()
adapter_goal.trajectory.joint_names = JOINTS
for time_value, values in ((0.0, list(q_locked)), (1.0, target_from(q_locked))):
    point = JointTrajectoryPoint()
    point.positions = [float(v) for v in values]
    point.time_from_start.sec = int(time_value)
    adapter_goal.trajectory.points.append(point)
transport_lock, result_lock = call_action(
    FollowJointTrajectory, "/motion/follow_joint_trajectory", adapter_goal, timeout=20.0
)
assert transport_lock.get("accepted"), transport_lock
assert result_lock is not None and int(result_lock.error_code) != 0, result_lock
assert has_cyrillic(result_lock.error_string), result_lock.error_string
transport_locked, result_locked = move_group_goal(target_from(q_locked), timeout=30.0)
assert result_locked is not None and int(result_locked.error_code.val) != 1, (
    f"MoveIt исполнил цель в LOCKED: "
    f"{result_locked.error_code.val if result_locked else None}"
)
time.sleep(0.8)
assert int(motion_status().drive_command_count) == drive_locked, "Счётчик команд вырос в LOCKED"
assert joint_drift(q_locked, joints()) < 0.01, "Суставы сдвинулись в LOCKED"
assert motion_status().state == "LOCKED"
unlock = control("unlock", "снятие блокировки после проверки MoveIt")
assert unlock.success and unlock.status.state == "IDLE"
print(json.dumps({
    "moveit": "ok",
    "drive_before": drive0,
    "drive_after_move_group": drive1,
    "drive_after_execute_trajectory": drive2,
    "locked_error": result_lock.error_string,
    "locked_moveit_error": int(result_locked.error_code.val),
    "locked_drive": drive_locked,
    "q_targets": [target1[0], target2[0]],
    "q_reached": [q1[0], q2[0]],
}, ensure_ascii=False))
""",
        timeout=180,
    )
    assert data["moveit"] == "ok"
    assert data["drive_after_move_group"] > data["drive_before"]
    assert data["drive_after_execute_trajectory"] > data["drive_after_move_group"]
    assert data["locked_drive"] > 0


def test_foxglove_joint_trajectory_topic_high_level(motion_session: MotionSession) -> None:
    """Foxglove-топик /motion/joint_trajectory принимает одну точку как цель и явную траекторию."""
    data = _run_probe(
        motion_session,
        r"""
reset_idle_unlocked()
assert wait_scene_consistent(20.0), "Сцена не согласована"
assert wait_until(
    lambda: node.count_subscribers("/motion/joint_trajectory") >= 1,
    10.0,
    message="подписчик Motion Manager на /motion/joint_trajectory",
)
assert node.count_subscribers("/iiwa_arm_controller/joint_trajectory") == 0, (
    "В публичном графе не должно быть подписчика низкоуровневого топика JTC"
)
topic_pub = node.create_publisher(JointTrajectory, "/motion/joint_trajectory", 10)
assert wait_until(
    lambda: topic_pub.get_subscription_count() >= 1,
    10.0,
    message="сопряжение publisher/subscriber /motion/joint_trajectory",
)


def nudge(q, delta=0.06):
    target = list(q)
    step = delta if q[0] <= 2.4 else -delta
    target[0] = max(-2.8, min(2.8, q[0] + step))
    return target


def publish_single(target, time_sec=4, joint_names=None, velocities=None):
    msg = JointTrajectory()
    msg.header.frame_id = ""
    msg.joint_names = list(JOINTS if joint_names is None else joint_names)
    point = JointTrajectoryPoint()
    point.positions = [float(v) for v in target]
    if velocities is not None:
        point.velocities = [float(v) for v in velocities]
    point.time_from_start.sec = int(time_sec)
    point.time_from_start.nanosec = 0
    msg.points = [point]
    topic_pub.publish(msg)


def wait_idle(timeout=45.0):
    assert wait_until(
        lambda: motion_status().state in ("IDLE", "READY"),
        timeout,
        message="IDLE после движения из /motion/joint_trajectory",
    ), (motion_status().state, motion_status().code, motion_status().message)


q0 = wait_joints_stable()
drive0 = int(motion_status().drive_command_count)

# 1. Одна точка (как в JSON пользователя): трактуется как суставная цель через планировщик Motion Manager.
target1 = nudge(q0)
publish_single(target1, time_sec=4)
assert wait_until(
    lambda: int(motion_status().drive_command_count) > drive0,
    35.0,
    message="реальная команда приводу после одноточечной цели",
), (motion_status().state, motion_status().code, motion_status().message)
wait_idle()
assert wait_until(
    lambda: joint_drift(target1, joints()) < 0.08,
    20.0,
    message="достижение суставной цели",
), (target1, joints())
q1 = wait_joints_stable()
drive1 = int(motion_status().drive_command_count)

# 2. Явная траектория из трёх точек (положения и время, без скоростей/ускорений).
target2 = nudge(q1, delta=-0.05)
msg = JointTrajectory()
msg.header.frame_id = ""
msg.joint_names = list(JOINTS)
for time_value, values in (
    (0.0, list(q1)),
    (1.0, [(a + b) / 2.0 for a, b in zip(q1, target2)]),
    (2.0, list(target2)),
):
    point = JointTrajectoryPoint()
    point.positions = [float(v) for v in values]
    point.time_from_start.sec = int(time_value)
    msg.points.append(point)
topic_pub.publish(msg)
assert wait_until(
    lambda: int(motion_status().drive_command_count) > drive1,
    35.0,
    message="реальная команда приводу после траектории",
), (motion_status().state, motion_status().code, motion_status().message)
wait_idle()
assert wait_until(
    lambda: joint_drift(target2, joints()) < 0.08,
    20.0,
    message="достижение конечной точки траектории",
), (target2, joints())
q2 = wait_joints_stable()
drive2 = int(motion_status().drive_command_count)

# 3. Одноточечная цель, совпадающая с текущим положением, не ломает планирование.
publish_single(list(q2), time_sec=1)
assert wait_until(
    lambda: int(motion_status().drive_command_count) > drive2,
    30.0,
    message="удерживающая команда приводу для цели в текущей позе",
), (motion_status().state, motion_status().code, motion_status().message)
wait_idle()
drive3 = int(motion_status().drive_command_count)

# 4. Некорректный ввод отклоняется без команды приводу и движения суставов.
bad_short = JointTrajectory()
bad_short.joint_names = list(JOINTS[:6])
point = JointTrajectoryPoint()
point.positions = [0.0] * 6
point.time_from_start.sec = 1
bad_short.points = [point]
topic_pub.publish(bad_short)
publish_single(target2, time_sec=1, velocities=[0.5] * 7)
time.sleep(1.0)
assert int(motion_status().drive_command_count) == drive3, "Некорректный ввод отправил команду приводу"
assert joint_drift(q2, joints()) < 0.01, "Некорректный ввод сдвинул суставы"

# 5. В LOCKED топик не исполняется, счётчик не растёт, суставы не двигаются.
lock_res = control("lock", "проверка топика в LOCKED")
assert lock_res.success and lock_res.status.state == "LOCKED"
q_locked = joints()
drive_locked = int(motion_status().drive_command_count)
publish_single(nudge(q_locked), time_sec=4)
time.sleep(1.2)
assert int(motion_status().drive_command_count) == drive_locked, (
    "Топик /motion/joint_trajectory отправил команду приводу в LOCKED"
)
assert joint_drift(q_locked, joints()) < 0.01, "Суставы сдвинулись в LOCKED"
assert motion_status().state == "LOCKED"
unlock = control("unlock", "снятие блокировки после проверки топика")
assert unlock.success and unlock.status.state == "IDLE"
print(json.dumps({
    "topic": "ok",
    "drive_before": drive0,
    "drive_after_goal": drive1,
    "drive_after_trajectory": drive2,
    "drive_after_hold": drive3,
    "locked_drive": drive_locked,
    "q_targets": [target1[0], target2[0]],
    "q_reached": [q2[0]],
}, ensure_ascii=False))
""",
        timeout=200,
    )
    assert data["topic"] == "ok"
    assert data["drive_after_goal"] > data["drive_before"]
    assert data["drive_after_trajectory"] > data["drive_after_goal"]
    assert data["drive_after_hold"] > data["drive_after_trajectory"]
    log_text = motion_session.log_text()
    assert "/motion/joint_trajectory отклонена" in log_text, (
        "Отказ топика должен попадать в журнал Motion Manager с русской причиной"
    )
    assert "INVALID_REQUEST" in log_text and "MOTION_LOCKED" in log_text, (
        "Журнал должен содержать коды отказа INVALID_REQUEST и MOTION_LOCKED"
    )


def test_states_and_sequence_external_action_races(motion_session: MotionSession) -> None:
    """«Состояния» и профиль 08: гонка плана/Servo и sequence/внешнего action."""
    data = _run_probe(
        motion_session,
        r"""
reset_idle_unlocked()
assert wait_scene_consistent(20.0)
q_base = wait_joints()

# Готовим свежий план для гонки «исполнение плана против Servo».
target_a = list(q_base)
target_a[0] = min(2.5, max(-2.5, q_base[0] + 0.10))
prep = plan_only_joints(target_a, speed=0.8)
assert prep.success, prep.message
assert prep.state == "READY"
plan_id = prep.plan_id

# Состояния: одновременно исполнение плана и Servo.
barrier = threading.Barrier(3)
results = {}

def run_execute():
    req = make_request("execute", plan_id=plan_id, source="race:plan")
    barrier.wait()
    results["plan"] = submit_motion(req, timeout=60.0)

def run_servo():
    barrier.wait()
    results["servo"] = start_servo("race-servo", timeout=1.5, source="race:servo")

t1 = threading.Thread(target=run_execute)
t2 = threading.Thread(target=run_servo)
t1.start(); t2.start()
barrier.wait()
t1.join(timeout=60.0); t2.join(timeout=60.0)
assert "plan" in results and "servo" in results, results
plan_res = results["plan"]
servo_res = results["servo"]
plan_ok = bool(plan_res.success)
servo_ok = bool(servo_res.success)
assert plan_ok != servo_ok, (
    f"Одновременные запросы должны дать ровно одного владельца: "
    f"plan={plan_res.code}/{plan_res.message}, servo={servo_res.code}/{servo_res.message}"
)
loser = servo_res if plan_ok else plan_res
assert loser.code in ("OWNERSHIP_CONFLICT", "MOTION_BUSY"), loser.code
assert has_cyrillic(loser.message), loser.message
# Если победил Servo, завершаем его контролируемым остановом; если план — ждём завершения.
if servo_ok:
    stop_res = control("stop", "завершение победителя-гонки Servo")
    assert stop_res.success, stop_res.message
else:
    assert wait_until(lambda: motion_status().state in ("IDLE", "READY"), 60.0, message="завершение плана")
# Убеждаемся, что проигравший запрос не стартовал автоматически после завершения победителя.
assert wait_until(lambda: motion_status().state in ("IDLE", "READY"), 30.0, message="IDLE после гонки")
st_after_race = motion_status()
assert st_after_race.state in ("IDLE", "READY") and not st_after_race.servo_active, (
    f"Отложенный запуск после гонки: {st_after_race.state} servo={st_after_race.servo_active}"
)
q_after_race = joints()
time.sleep(1.2)
st_later = motion_status()
assert st_later.state in ("IDLE", "READY") and not st_later.servo_active, (
    f"Проигравший запрос запустился позже: {st_later.state} {st_later.code}"
)
q_after_wait = joints()
if plan_ok:
    assert joint_drift(q_after_race, q_after_wait) < 0.02, "Движение продолжилось после завершения плана"
else:
    # План проиграл Servo: после останова он не должен исполняться сам.
    dr = joint_drift(q_after_race, q_after_wait)
    assert dr < 0.02, f"План автоматически стартовал после Servo: {dr}"
    # Проверяем, что план всё ещё можно исполнить явно (нет отложенного триггера).
    reset_idle_unlocked()

# Гонка sequence и внешнего action (двух источников высокоуровневых целей).
reset_idle_unlocked()
q_race2 = joints()
race_target = list(q_race2)
race_target[0] = min(2.5, max(-2.5, q_race2[0] + 0.08))
action_goal = MoveToJoints.Goal()
action_goal.joints = race_target
action_goal.speed = 0.5
action_goal.pipeline = "pilz_industrial_motion_planner"
action_goal.planner_id = "PTP"
action_goal.planning_time = 3.0

seq_req = MotionRequest()
seq_req.mode = "plan_and_execute"
seq_req.pipeline = "pilz_industrial_motion_planner"
seq_req.planner_id = "SEQUENCE"
seq_req.speed = 0.5
seq_req.planning_time = 3.0
seq_req.timeout = 15.0
seq_req.source = "race:sequence"
seq_goal = MotionGoal()
seq_goal.type = "sequence"
seg1 = __import__("iiwa_msgs.msg", fromlist=["PilzSegment"]).PilzSegment()
seg1.motion = "ptp"
seg1.goal_type = "joints"
seg1_target = list(q_race2)
seg1_target[0] = min(2.5, max(-2.5, q_race2[0] + 0.04))
seg1.joints = seg1_target
seg1.blend_radius = 0.0
seg2 = __import__("iiwa_msgs.msg", fromlist=["PilzSegment"]).PilzSegment()
seg2.motion = "ptp"
seg2.goal_type = "joints"
seg2.joints = race_target
seg2.blend_radius = 0.0
seq_goal.segments = [seg1, seg2]
seq_req.goal = seq_goal

barrier2 = threading.Barrier(3)
results2 = {}

def run_external_action():
    barrier2.wait()
    results2["action"] = call_action(MoveToJoints, "/cobot/move_to_joints", action_goal, timeout=60.0)

def run_sequence():
    barrier2.wait()
    results2["sequence"] = submit_motion(seq_req, timeout=60.0)

t3 = threading.Thread(target=run_external_action)
t4 = threading.Thread(target=run_sequence)
t3.start(); t4.start()
barrier2.wait()
t3.join(timeout=60.0); t4.join(timeout=60.0)
assert "action" in results2 and "sequence" in results2, results2
a_transport, a_result = results2["action"]
s_result = results2["sequence"]
if a_transport.get("error") == "ACTION_SERVER_UNAVAILABLE":
    raise AssertionError("Action-сервер /cobot/move_to_joints недоступен")
action_ok = bool(a_transport.get("accepted") and a_result is not None and a_result.success)
sequence_ok = bool(s_result.success)
assert action_ok != sequence_ok, (
    f"Гонка sequence/external action дала не одного владельца: "
    f"action={a_transport}/{getattr(a_result, 'code', None)}/{getattr(a_result, 'message', None)}, "
    f"sequence={s_result.code}/{s_result.message}"
)
loser_code = None
loser_msg = ""
if action_ok:
    loser_code = s_result.code
    loser_msg = s_result.message
else:
    loser_code = a_result.code
    loser_msg = a_result.message
assert loser_code in ("OWNERSHIP_CONFLICT", "MOTION_BUSY"), loser_code
assert has_cyrillic(loser_msg), loser_msg
assert wait_until(lambda: motion_status().state in ("IDLE", "READY"), 60.0, message="конец гонки sequence/action")
st_race2 = motion_status()
assert st_race2.state in ("IDLE", "READY"), (st_race2.state, st_race2.code, st_race2.message)
q_end = joints()
time.sleep(1.0)
assert joint_drift(q_end, joints()) < 0.02, "После гонки sequence/action движение продолжилось"
assert not motion_status().servo_active

# Дополнительно: sequence во время активного Servo получает конфликт без отложенного старта.
reset_idle_unlocked()
assert start_servo("race-seq-servo", timeout=1.5, source="test").success
seq_during = submit_motion(seq_req, timeout=20.0)
assert not seq_during.success and seq_during.code in ("OWNERSHIP_CONFLICT", "MOTION_BUSY"), (
    seq_during.code,
    seq_during.message,
)
assert has_cyrillic(seq_during.message), seq_during.message
stop_servo = control("stop", "завершение Servo перед проверкой отложенного sequence")
assert stop_servo.success, stop_servo.message
st_seq_later = motion_status()
q_seq_later = joints()
time.sleep(1.0)
assert st_seq_later.state in ("IDLE", "READY") and motion_status().state in ("IDLE", "READY")
assert joint_drift(q_seq_later, joints()) < 0.02, "Sequence запустилась после остановки Servo"

print(json.dumps({
    "races": "ok",
    "plan_ok": plan_ok,
    "servo_ok": servo_ok,
    "loser_code": loser.code,
    "action_ok": action_ok,
    "sequence_ok": sequence_ok,
    "second_loser_code": loser_code,
    "seq_vs_servo_code": seq_during.code,
}, ensure_ascii=False))
""",
        timeout=230,
    )
    assert data["races"] == "ok"
    assert data["plan_ok"] != data["servo_ok"]
    assert data["action_ok"] != data["sequence_ok"]


def test_web_trajectory_adapter_has_no_direct_controller_publish() -> None:
    """Веб-модуль траекторий — адаптер к Motion Manager без прямой публикации."""
    text = (SRC / "iiwa_web" / "iiwa_web" / "trajectory.py").read_text(encoding="utf-8")
    assert "/iiwa_arm_controller/joint_trajectory" not in text, (
        "Веб-адаптер всё ещё содержит прямой низкоуровневый топик контроллера"
    )
    assert "/motion/submit" in text, "Веб-адаптер не передаёт траекторию в Motion Manager"
    assert "/motion/control" in text, "Веб-останов не проходит через Motion Manager"
    assert ".publish(" not in text, "Веб-адаптер не должен публиковать напрямую в ROS-топики"


def test_attached_object_follows_tool_without_revision_change_and_detaches(
    motion_session: MotionSession,
) -> None:
    """Захваченная деталь следует за инструментом без роста ревизии и освобождается с ростом ревизии."""
    data = _run_probe(
        motion_session,
        r"""
from iiwa_msgs.srv import AttachObject, DetachObject, GetScene
from geometry_msgs.msg import Pose, Point, Quaternion, Vector3
from moveit_msgs.srv import GetPlanningScene

reset_idle_unlocked()
assert wait_scene_consistent(20.0), "Сцена не согласована"
object_id = "stage08_held_box"
delete_req = DeleteSceneObject.Request(); delete_req.id = object_id
try:
    call_service(DeleteSceneObject, "/scene/delete_object", delete_req, timeout=20.0)
except Exception:
    pass

create_req = CreateSceneObject.Request()
create_req.object.id = object_id
create_req.object.shape = "box"
create_req.object.dimensions = Vector3(x=0.06, y=0.05, z=0.04)
create_req.object.pose.position = Point(x=0.8, y=0.0, z=0.2)
create_req.object.pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
create_req.object.frame_id = "world"
create_req.object.is_static = True
create_req.object.collision_enabled = True
created = call_service(CreateSceneObject, "/scene/create_object", create_req, timeout=45.0)
assert created.success, (created.code, created.message)
assert wait_scene_consistent(20.0)

def quat_mul(a, b):
    ax, ay, az, aw = a; bx, by, bz, bw = b
    return [aw*bx+ax*bw+ay*bz-az*by, aw*by-ax*bz+ay*bw+az*bx,
            aw*bz+ax*by-ay*bx+az*bw, aw*bw-ax*bx-ay*by-az*bz]

def quat_rotate(q, v):
    x, y, z, w = q; vx, vy, vz = v
    tx = 2.0*(y*vz-z*vy); ty = 2.0*(z*vx-x*vz); tz = 2.0*(x*vy-y*vx)
    return [vx+w*tx+(y*tz-z*ty), vy+w*ty+(z*tx-x*tz), vz+w*tz+(x*ty-y*tx)]

def pose_compose(parent, child):
    r = quat_rotate(parent[3:7], child[0:3])
    q = quat_mul(parent[3:7], child[3:7])
    return [parent[0]+r[0], parent[1]+r[1], parent[2]+r[2], *q]

def pose_close(a, b, pos_tol=1e-3, ang_tol=1e-2):
    dpos = math.sqrt(sum((a[i]-b[i])**2 for i in range(3)))
    dot = abs(sum(a[3+i]*b[3+i] for i in range(4)))
    dot = max(-1.0, min(1.0, dot))
    return dpos <= pos_tol and 2.0*math.acos(dot) <= ang_tol

def scene_object():
    resp = call_service(GetScene, "/scene/get_scene", GetScene.Request(), timeout=10.0)
    assert resp.success, resp.message
    for obj in resp.snapshot.objects:
        if str(obj.id) == object_id:
            return resp.snapshot, obj
    return resp.snapshot, None

def fk_tcp(q):
    req = ComputeFK.Request()
    req.joint_positions = [float(v) for v in q]
    req.link_name = "tcp"
    req.frame_id = "world"
    resp = call_service(ComputeFK, "/planning/forward_kinematics", req, timeout=10.0)
    assert resp.success, (resp.code, resp.message)
    p = resp.pose.pose
    return [p.position.x, p.position.y, p.position.z,
            p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]

def planning_counts():
    req = GetPlanningScene.Request()
    req.components.components = 0xffffffff
    resp = call_service(GetPlanningScene, "/get_planning_scene", req, timeout=10.0)
    world = [item for item in resp.scene.world.collision_objects if str(item.id) == object_id]
    attached = [item for item in resp.scene.robot_state.attached_collision_objects
                if str(item.object.id) == object_id]
    return len(world), len(attached)

relative = [0.03, -0.02, 0.12, 0.0, 0.0, 0.0, 1.0]
attach_req = AttachObject.Request()
attach_req.id = object_id
attach_req.link_name = "tcp"
attach_req.use_relative_pose = True
attach_req.relative_pose = Pose(
    position=Point(x=relative[0], y=relative[1], z=relative[2]),
    orientation=Quaternion(x=0.0, y=0.0, z=0.0, w=1.0),
)
attached = call_service(AttachObject, "/scene/attach_object", attach_req, timeout=45.0)
assert attached.success, (attached.code, attached.message)
attach_revision = int(attached.revision)
assert attached.object.attached is True
_, attached_obj = scene_object()
old_pose = [attached_obj.pose.position.x, attached_obj.pose.position.y, attached_obj.pose.position.z,
            attached_obj.pose.orientation.x, attached_obj.pose.orientation.y,
            attached_obj.pose.orientation.z, attached_obj.pose.orientation.w]
old_stamp = [int(attached_obj.stamp.sec), int(attached_obj.stamp.nanosec)]
assert planning_counts() == (0, 1), planning_counts()

q0 = wait_joints()
target = list(q0)
target[1] = min(1.8, max(-1.8, q0[1] + 0.16))
plan = plan_only_joints(target, speed=0.8)
assert plan.success, (plan.code, plan.message)
executed = execute_plan(plan.plan_id)
assert executed.success, (executed.code, executed.message)
wait_joints_stable()
assert wait_scene_consistent(20.0)

def moved_and_updated():
    snap, obj = scene_object()
    if obj is None:
        return False
    pose = [obj.pose.position.x, obj.pose.position.y, obj.pose.position.z,
            obj.pose.orientation.x, obj.pose.orientation.y, obj.pose.orientation.z,
            obj.pose.orientation.w]
    dpos = math.sqrt(sum((pose[i]-old_pose[i])**2 for i in range(3)))
    return dpos > 0.02
assert wait_until(moved_and_updated, 15.0, message="движение прикреплённого объекта")
snap, obj = scene_object()
pose = [obj.pose.position.x, obj.pose.position.y, obj.pose.position.z,
        obj.pose.orientation.x, obj.pose.orientation.y, obj.pose.orientation.z,
        obj.pose.orientation.w]
stamp = [int(obj.stamp.sec), int(obj.stamp.nanosec)]
current_q = wait_joints()
expected = pose_compose(fk_tcp(current_q), relative)
assert pose_close(pose, expected), (pose, expected)
assert int(snap.revision) == attach_revision, (snap.revision, attach_revision)
assert stamp != old_stamp, (stamp, old_stamp)
assert planning_counts() == (0, 1), planning_counts()

detach_req = DetachObject.Request(); detach_req.id = object_id
detached = call_service(DetachObject, "/scene/detach_object", detach_req, timeout=45.0)
assert detached.success, (detached.code, detached.message)
assert int(detached.revision) > attach_revision, (detached.revision, attach_revision)
assert detached.object.attached is False
assert wait_scene_consistent(20.0)
assert planning_counts() == (1, 0), planning_counts()
snap2, obj2 = scene_object()
pose2 = [obj2.pose.position.x, obj2.pose.position.y, obj2.pose.position.z,
         obj2.pose.orientation.x, obj2.pose.orientation.y, obj2.pose.orientation.z,
         obj2.pose.orientation.w]
assert pose_close(pose2, expected), (pose2, expected)
delete_req2 = DeleteSceneObject.Request(); delete_req2.id = object_id
deleted = call_service(DeleteSceneObject, "/scene/delete_object", delete_req2, timeout=45.0)
assert deleted.success, (deleted.code, deleted.message)
print(json.dumps({
    "attach_revision": attach_revision,
    "detach_revision": int(detached.revision),
    "pose_delta": math.sqrt(sum((pose[i]-expected[i])**2 for i in range(3))),
    "stamp_updated": stamp != old_stamp,
}, ensure_ascii=False))
""",
        timeout=140,
    )
    assert data["detach_revision"] > data["attach_revision"]
    assert data["pose_delta"] <= 1e-3
    assert data["stamp_updated"] is True
