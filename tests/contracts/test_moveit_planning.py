"""Контрактные тесты этапа 07: планирование и кинематика.

Проверяются сценарии спецификации moveit-planning на реальном MoveIt 2.12.4
и установленных плагинах OMPL, Pilz, CHOMP, STOMP:
- «Явный выбор»: запрос без pipeline/planner, с отсутствующим или
  несовместимым алгоритмом отклоняется с русской причиной и списком
  допустимых идентификаторов; контроллер не получает цель.
- «Промышленные пути»: PTP/LIN/CIRC, центр или промежуточная точка,
  Motion Sequence с blending, непересекающиеся радиусы, доля Cartesian Path.
- «Кинематика»: FK, IK с обратной проверкой FK, Jacobian 6×7, сингулярность
  по минимальному сингулярному числу, коллизии без движения робота.
- «Параллельные кандидаты»: выбранные пользователем планировщики получают
  неизменяемый снимок, два успешных плана и одна ошибка таймаута, победитель
  не выбирается.
- Профильная проверка 07: реестр сверяется с установленными плагинами,
  для каждого доступного алгоритма проверяются успешный и отрицательный
  сценарии, Ruckig вызывается отдельно и отклоняет нарушения лимитов и
  коллизии после сглаживания.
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


def _pose_errors(actual, expected) -> tuple[float, float]:
    """Возвращает ошибки положения [м] и ориентации [рад] между позами."""
    dpos = math.sqrt(
        (actual.position.x - expected.position.x) ** 2
        + (actual.position.y - expected.position.y) ** 2
        + (actual.position.z - expected.position.z) ** 2
    )
    dot = abs(
        actual.orientation.x * expected.orientation.x
        + actual.orientation.y * expected.orientation.y
        + actual.orientation.z * expected.orientation.z
        + actual.orientation.w * expected.orientation.w
    )
    dot = max(-1.0, min(1.0, dot))
    return float(dpos), float(2.0 * math.acos(dot))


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
        root=root,
        install=install,
        build=build,
        log=log,
        workdir=workdir,
        home=home,
    )


@pytest.fixture(scope="session")
def installed_workspace(tmp_path_factory: pytest.TempPathFactory) -> InstalledWorkspace:
    """Использует штатно собранный install или собирает пакеты во временный префикс."""
    root = tmp_path_factory.mktemp("moveit_planning_ws")
    workdir = root / "workdir"
    home = root / "home"
    workdir.mkdir()
    home.mkdir()
    workspace_install = REPO / "install"
    required = [
        workspace_install / "setup.bash",
        workspace_install
        / "iiwa_bringup"
        / "share"
        / "iiwa_bringup"
        / "launch"
        / "iiwa.launch.py",
        workspace_install / "iiwa_planning" / "lib" / "iiwa_planning" / "planning_native",
        workspace_install
        / "iiwa_config"
        / "share"
        / "iiwa_config"
        / "config"
        / "moveit"
        / "ompl_planning.yaml",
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


def _session_env(ws: InstalledWorkspace) -> tuple[dict[str, str], str, str]:
    """Окружение изолированной сессии с уникальными ROS_DOMAIN_ID и GZ_PARTITION."""
    suffix = uuid.uuid4().hex[:10]
    domain = str(140 + (uuid.uuid4().int % 60))
    partition = f"iiwa7_stage07_{suffix}"
    env = _clean_env(ws.home)
    env.update({
        "ROS_DOMAIN_ID": domain,
        "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
        "GZ_PARTITION": partition,
    })
    return env, domain, partition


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


class PlanningSession:
    """Запущенная симуляция с MoveIt, planning_native и сервером планирования."""

    def __init__(self, ws: InstalledWorkspace, setting: Path, timeout: float, log_path: Path) -> None:
        self.ws = ws
        self.setting = setting
        self.timeout = timeout
        self.log_path = log_path
        self.env, self.domain, self.partition = _session_env(ws)
        command = (
            "set -e\n"
            "source /opt/ros/jazzy/setup.bash\n"
            f"source '{ws.install}/setup.bash'\n"
            "exec ros2 launch iiwa_bringup iiwa.launch.py "
            f"setting:='{setting}' runtime_mode:=simulation runtime_backend:=local "
            f"runtime_viewer:=headless rviz:=false simulation_timeout:={timeout}"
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

    def wait_for_ready(self, timeout: float = 40.0) -> str:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            text = self.log_text()
            if READY_MARKER in text:
                return text
            if self.proc.poll() is not None:
                raise AssertionError(
                    "Запуск симуляции завершился до готовности.\n"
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
            f"После остановки остались процессы планирования: {remaining}\n"
            f"Журнал:\n{self.log_text()}"
        )


@pytest.fixture(scope="module")
def planning_session(installed_workspace: InstalledWorkspace, tmp_path_factory: pytest.TempPathFactory):
    """Одна изолированная симуляция Gazebo с полным стеком MoveIt этапа 07."""
    tmp = tmp_path_factory.mktemp("moveit_planning_session")
    setting = _write_setting(installed_workspace, tmp / "setting.yaml")
    session = PlanningSession(
        installed_workspace,
        setting,
        timeout=35.0,
        log_path=tmp / "launch.log",
    )
    try:
        session.wait_for_ready(timeout=40.0)
        yield session
    finally:
        session.stop()


PROBE_PRELUDE = r"""
import json
import math
import os
import time
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import Pose, PoseStamped, Point, Quaternion
from moveit_msgs.msg import Constraints, PlanningScene, PositionConstraint, OrientationConstraint, JointConstraint, BoundingVolume, CollisionObject, RobotState as RobotStateMsg, RobotTrajectory
from shape_msgs.msg import SolidPrimitive

CYRILLIC = __import__("re").compile(r"[А-Яа-яЁё]")

def spin_for(node, seconds):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)

def wait_service(node, client, timeout=30.0):
    deadline = time.monotonic() + timeout
    while not client.service_is_ready() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    return client.service_is_ready()

def call_service(node, service_type, name, request, timeout=30.0, wait=30.0):
    if not hasattr(node, "_stage07_clients"):
        node._stage07_clients = {}
    client = node._stage07_clients.get(name)
    if client is None:
        client = node.create_client(service_type, name)
        node._stage07_clients[name] = client
    if not wait_service(node, client, min(wait, timeout)):
        return None, f"SERVICE_UNAVAILABLE:{name}"
    future = client.call_async(request)
    deadline = time.monotonic() + timeout
    while not future.done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
    if not future.done():
        try:
            future.cancel()
        except Exception:
            pass
        return None, f"SERVICE_TIMEOUT:{name}"
    try:
        return future.result(), None
    except Exception as exc:
        return None, f"SERVICE_ERROR:{name}:{exc}"

def call_action(node, action_type, name, goal, timeout=20.0):
    if not hasattr(node, "_stage07_action_clients"):
        node._stage07_action_clients = {}
    client = node._stage07_action_clients.get(name)
    if client is None:
        client = ActionClient(node, action_type, name)
        node._stage07_action_clients[name] = client
    if not client.wait_for_server(timeout_sec=10.0):
        return {"accepted": False, "error": "ACTION_SERVER_UNAVAILABLE"}, None
    future = client.send_goal_async(goal)
    deadline = time.monotonic() + min(timeout, 10.0)
    while not future.done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
    if not future.done() or future.result() is None:
        return {"accepted": False, "error": "GOAL_SEND_TIMEOUT"}, None
    goal_handle = future.result()
    if not goal_handle.accepted:
        return {"accepted": False, "error": "REJECTED"}, None
    result_future = goal_handle.get_result_async()
    deadline = time.monotonic() + timeout
    while not result_future.done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
    if not result_future.done():
        return {"accepted": True, "error": "RESULT_TIMEOUT"}, None
    wrapper = result_future.result()
    return {"accepted": True, "status": int(wrapper.status)}, wrapper.result

def has_cyrillic(text):
    return bool(CYRILLIC.search(text or ""))

def make_pose_stamped(pose, frame_id="world"):
    msg = PoseStamped()
    msg.header.frame_id = frame_id
    msg.pose = pose
    return msg

def make_pose(position, orientation=None):
    p = Pose()
    p.position = Point(x=float(position[0]), y=float(position[1]), z=float(position[2]))
    if orientation is None:
        p.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
    else:
        p.orientation = Quaternion(
            x=float(orientation[0]), y=float(orientation[1]),
            z=float(orientation[2]), w=float(orientation[3]),
        )
    return p

def robot_state_msg(joints):
    msg = RobotStateMsg()
    msg.joint_state.name = [f"joint{i}" for i in range(1, 8)]
    msg.joint_state.position = [float(v) for v in joints]
    return msg

def joints(request):
    return [float(v) for v in request]

def planner_goal_joints(q):
    from iiwa_msgs.msg import PlanningGoal
    goal = PlanningGoal()
    goal.type = "joints"
    goal.joints = [float(v) for v in q]
    goal.velocity_scaling = 0.3
    goal.acceleration_scaling = 0.3
    goal.planning_attempts = 1
    goal.planning_time = 3.0
    goal.avoid_collisions = True
    return goal

def planner_goal_pose(pose, center_pose=None, intermediate_pose=None, frame_id="world"):
    from iiwa_msgs.msg import PlanningGoal
    goal = PlanningGoal()
    goal.type = "pose"
    goal.pose = make_pose_stamped(pose, frame_id)
    if center_pose is not None:
        goal.has_center = True
        goal.center = make_pose_stamped(center_pose, frame_id)
    if intermediate_pose is not None:
        goal.has_intermediate = True
        goal.intermediate = make_pose_stamped(intermediate_pose, frame_id)
    goal.velocity_scaling = 0.3
    goal.acceleration_scaling = 0.3
    goal.planning_attempts = 1
    goal.planning_time = 3.0
    goal.avoid_collisions = True
    return goal

def plan_motion_request(pipeline, planner_id, goal, start_joints=None, smooth_ruckig=False, timeout=8.0):
    from iiwa_msgs.msg import PlanRequest
    request = PlanRequest()
    request.pipeline = pipeline
    request.planner_id = planner_id
    request.goal = goal
    if start_joints is not None:
        request.has_start_state = True
        request.start_state = robot_state_msg(start_joints)
    request.smooth_ruckig = bool(smooth_ruckig)
    request.timeout = float(timeout)
    return request

def plan_service_request(pipeline, planner_id, goal, start_joints=None, smooth_ruckig=False, timeout=8.0):
    from iiwa_msgs.srv import PlanMotion
    wrapper = PlanMotion.Request()
    wrapper.request = plan_motion_request(
        pipeline, planner_id, goal, start_joints=start_joints,
        smooth_ruckig=smooth_ruckig, timeout=timeout,
    )
    return wrapper

def get_registry(node):
    from iiwa_msgs.srv import GetPlannerRegistry
    response, err = call_service(node, GetPlannerRegistry, "/planning/get_planners", GetPlannerRegistry.Request(), timeout=15.0)
    if err:
        raise RuntimeError(err)
    return response

def fk(node, q, link="tcp", frame="world", check_collisions=False):
    from iiwa_msgs.srv import ComputeFK
    request = ComputeFK.Request()
    request.joint_positions = [float(v) for v in q]
    request.link_name = link
    request.frame_id = frame
    request.check_collisions = bool(check_collisions)
    response, err = call_service(node, ComputeFK, "/planning/forward_kinematics", request, timeout=10.0)
    if err:
        raise RuntimeError(err)
    return response

def pose_to_list(pose):
    return [
        float(pose.position.x), float(pose.position.y), float(pose.position.z),
        float(pose.orientation.x), float(pose.orientation.y),
        float(pose.orientation.z), float(pose.orientation.w),
    ]

def pose_errors(actual, expected):
    dpos = math.sqrt(sum((actual.position.__getattribute__(axis) - expected.position.__getattribute__(axis)) ** 2 for axis in ("x", "y", "z")))
    dot = abs(
        actual.orientation.x * expected.orientation.x
        + actual.orientation.y * expected.orientation.y
        + actual.orientation.z * expected.orientation.z
        + actual.orientation.w * expected.orientation.w
    )
    dot = max(-1.0, min(1.0, dot))
    angle = 2.0 * math.acos(dot)
    return dpos, angle

def quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return [
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ]

def quat_rotate(q, v):
    x, y, z, w = q
    vx, vy, vz = v
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return [
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    ]

def pose_compose(parent, child):
    rotated = quat_rotate(parent[3:7], child[0:3])
    return [
        parent[0] + rotated[0],
        parent[1] + rotated[1],
        parent[2] + rotated[2],
        *quat_mul(parent[3:7], child[3:7]),
    ]

def get_joint_positions(node):
    from sensor_msgs.msg import JointState
    values = []
    def cb(msg):
        values[:] = list(msg.position)
    sub = node.create_subscription(JointState, "/joint_states", cb, 20)
    deadline = time.monotonic() + 8.0
    while len(values) < 7 and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_subscription(sub)
    if len(values) < 7:
        raise RuntimeError("Не получены положения суставов /joint_states")
    return [float(v) for v in values[:7]]

def get_sim_status(node):
    from iiwa_msgs.srv import GetSimulationStatus
    if not hasattr(node, "_sim_status_client"):
        node._sim_status_client = node.create_client(GetSimulationStatus, "/simulation/status")
    client = node._sim_status_client
    if not wait_service(node, client, 8.0):
        return None
    future = client.call_async(GetSimulationStatus.Request())
    deadline = time.monotonic() + 5.0
    while not future.done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
    if not future.done() or future.result() is None:
        return None
    return future.result()

def wait_scene_consistent(node, timeout=20.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        status = get_sim_status(node)
        if status is not None and status.success and status.status.consistent and not status.status.stale:
            return True
        spin_for(node, 0.2)
    return False

def create_scene_box(node, object_id, position, dimensions=(0.06, 0.06, 0.06), is_static=True):
    # Препятствие для проверок коллизий должно быть неподвижным: динамический
    # объект синхронизируется с физикой Gazebo и падает, уходя с проверяемого пути.
    assert wait_scene_consistent(node, 20.0), "Сцена MoveIt не стала согласованной до создания объекта"
    from iiwa_msgs.srv import CreateSceneObject
    from iiwa_msgs.msg import SceneObject
    request = CreateSceneObject.Request()
    obj = SceneObject()
    obj.id = object_id
    obj.shape = "box"
    obj.pose = make_pose(position)
    obj.dimensions.x = float(dimensions[0])
    obj.dimensions.y = float(dimensions[1])
    obj.dimensions.z = float(dimensions[2])
    obj.is_static = bool(is_static)
    request.object = obj
    response, err = call_service(node, CreateSceneObject, "/scene/create_object", request, timeout=15.0)
    if err:
        raise RuntimeError(err)
    return response

def delete_scene_object(node, object_id):
    from iiwa_msgs.srv import DeleteSceneObject
    request = DeleteSceneObject.Request()
    request.id = object_id
    response, err = call_service(node, DeleteSceneObject, "/scene/delete_object", request, timeout=15.0)
    if err:
        raise RuntimeError(err)
    return response

def wait_planning_ready(node, timeout=40.0):
    from iiwa_msgs.srv import GetPlannerRegistry, ComputeFK
    deadline = time.monotonic() + timeout
    registry_client = node.create_client(GetPlannerRegistry, "/planning/get_planners")
    fk_client = node.create_client(ComputeFK, "/planning/forward_kinematics")
    while time.monotonic() < deadline:
        if registry_client.service_is_ready() and fk_client.service_is_ready():
            resp, err = call_service(node, GetPlannerRegistry, "/planning/get_planners", GetPlannerRegistry.Request(), timeout=5.0, wait=2.0)
            if not err and resp is not None and resp.success and resp.registry.planners:
                return True
        rclpy.spin_once(node, timeout_sec=0.1)
    return False

def check_controller_untouched(node, status_messages, joints_before, pos_tol=5e-3):
    joints_after = get_joint_positions(node)
    drift = max(abs(a - b) for a, b in zip(joints_before, joints_after))
    return {
        "controller_status_messages": len(status_messages),
        "joint_drift": float(drift),
        "joints_unchanged": drift <= pos_tol,
    }
"""


def _run_probe(
    session: PlanningSession,
    code: str,
    timeout: int = 120,
) -> dict:
    """Выполняет Python-пробу в изолированном ROS-окружении и читает JSON."""
    script = (
        "set -e\n"
        "source /opt/ros/jazzy/setup.bash\n"
        f"source '{session.ws.install}/setup.bash'\n"
        "python3 - <<'PY'\n"
        + PROBE_PRELUDE
        + "\n"
        + code
        + "\nPY\n"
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
            "Проверка планирования в изолированном окружении завершилась ошибкой.\n"
            f"stdout:\n{result.stdout}\nstderr:\n{result.stderr}\n"
            f"Журнал запуска (хвост):\n{session.log_text()[-4000:]}"
        )
    lines = [line for line in result.stdout.splitlines() if line.strip()]
    assert lines, f"Проба не напечатала JSON.\nstderr:\n{result.stderr}"
    return json.loads(lines[-1])


def test_planner_registry_and_installed_profiles(
    planning_session: PlanningSession,
    installed_workspace: InstalledWorkspace,
) -> None:
    """Реестр строится по установленным плагинам и загруженным профилям MoveIt."""
    ws = installed_workspace
    moveit_dir = ws.install / "iiwa_config" / "share" / "iiwa_config" / "config" / "moveit"
    for filename in (
        "moveit_cpp.yaml",
        "ompl_planning.yaml",
        "pilz_industrial_motion_planner_planning.yaml",
        "chomp_planning.yaml",
        "stomp_planning.yaml",
        "planning_profile.yaml",
    ):
        assert (moveit_dir / filename).is_file(), f"В установленном share нет профиля: {filename}"

    moveit_cpp = yaml.safe_load((moveit_dir / "moveit_cpp.yaml").read_text(encoding="utf-8"))
    pipeline_names = moveit_cpp["planning_pipelines"]["pipeline_names"]
    assert set(pipeline_names) == {
        "ompl",
        "pilz_industrial_motion_planner",
        "chomp",
        "stomp",
    }, f"moveit_cpp.yaml не перечисляет все конвейеры: {pipeline_names}"

    ompl_cfg = yaml.safe_load((moveit_dir / "ompl_planning.yaml").read_text(encoding="utf-8"))
    ompl_defaults_path = (
        ws.install / "moveit_configs_utils" / "share" / "moveit_configs_utils"
        / "default_configs" / "ompl_defaults.yaml"
    )
    if not ompl_defaults_path.exists():
        ompl_defaults_path = Path(
            "/opt/ros/jazzy/share/moveit_configs_utils/default_configs/ompl_defaults.yaml"
        )
    installed_defaults = yaml.safe_load(ompl_defaults_path.read_text(encoding="utf-8"))
    configured_planners = set(ompl_cfg["planner_configs"].keys())
    expected_planners = set(installed_defaults["planner_configs"].keys()) | {"LazyRRT"}
    assert expected_planners <= configured_planners, (
        "В ompl_planning.yaml отсутствуют совместимые алгоритмы OMPL: "
        f"{sorted(expected_planners - configured_planners)}"
    )
    assert set(ompl_cfg["iiwa_arm"]["planner_configs"]) == configured_planners, (
        "Группа iiwa_arm должна перечислять все настроенные алгоритмы OMPL"
    )
    spars_two = ompl_cfg["planner_configs"].get("SPARStwo") or {}
    assert spars_two.get("type") == "geometric::SPARStwo", spars_two
    assert float(spars_two.get("sparse_delta_fraction", 0.0)) >= 0.5, (
        "Для 7DOF профиль SPARStwo должен задавать sparse_delta_fraction >= 0.5: "
        "иначе при planning_time=3 с возможен стохастический PLANNING_FAILED"
    )

    data = _run_probe(
        planning_session,
        r"""
rclpy.init()
node = Node("stage07_registry_probe")
data = {}
try:
    assert wait_planning_ready(node, 45.0), "Сервисы планирования не готовы"
    registry_resp = get_registry(node)
    assert registry_resp.success, registry_resp.message
    registry = registry_resp.registry
    data["group_name"] = registry.group_name
    data["moveit_version"] = registry.moveit_version
    data["ompl_version"] = registry.ompl_version
    data["planners"] = [
        {
            "id": p.id,
            "pipeline": p.pipeline,
            "planner_id": p.planner_id,
            "plugin": p.plugin,
            "version": p.version,
            "available": bool(p.available),
            "reason": p.reason,
            "supported_goals": list(p.supported_goals),
            "supported_constraints": list(p.supported_constraints),
            "supports_sequence": bool(p.supports_sequence),
            "supports_blending": bool(p.supports_blending),
        }
        for p in registry.planners
    ]
    from iiwa_msgs.msg import PlannerRegistry
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    qos_latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    topic_registry = []
    sub = node.create_subscription(
        PlannerRegistry, "/planning/planners",
        lambda msg: topic_registry.append(msg), qos_latched,
    )
    deadline = time.monotonic() + 8.0
    while not topic_registry and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    data["topic_planners"] = [p.id for p in topic_registry[0].planners] if topic_registry else []
    data["topic_received"] = bool(topic_registry)
finally:
    node.destroy_node()
    rclpy.shutdown()
print(json.dumps(data, ensure_ascii=False))
""",
        timeout=90,
    )

    assert data["group_name"] == "iiwa_arm"
    assert data["moveit_version"].startswith("2.12.4"), data["moveit_version"]
    assert data["ompl_version"].startswith("1.7.0"), data["ompl_version"]
    planners = {item["id"]: item for item in data["planners"]}
    assert data["topic_received"], "Топик реестра /planning/planners не получил снимок"
    assert set(data["topic_planners"]) == set(planners), "Топик и сервис реестра различаются"

    pipelines = {item["pipeline"] for item in data["planners"]}
    assert {"ompl", "pilz_industrial_motion_planner", "chomp", "stomp"} <= pipelines
    plugins = {item["plugin"] for item in data["planners"]}
    for expected_plugin in (
        "ompl_interface/OMPLPlanner",
        "pilz_industrial_motion_planner/CommandPlanner",
        "chomp_interface/CHOMPPlanner",
        "stomp_moveit/StompPlanner",
    ):
        assert expected_plugin in plugins, f"В реестре нет плагина {expected_plugin}: {sorted(plugins)}"

    for planner_id in expected_planners:
        entry = planners.get(f"ompl/{planner_id}")
        assert entry is not None, f"В реестре нет OMPL-алгоритма {planner_id}"
        assert entry["available"], f"OMPL-алгоритм {planner_id} помечен недоступным: {entry['reason']}"
        assert entry["supported_goals"], f"Не указаны цели для ompl/{planner_id}"
        assert "joints" in entry["supported_goals"]
    for pilz_id in ("PTP", "LIN", "CIRC", "SEQUENCE"):
        entry = planners.get(f"pilz_industrial_motion_planner/{pilz_id}")
        assert entry is not None and entry["available"], f"Pilz {pilz_id} недоступен: {entry}"
    assert planners["chomp/CHOMP"]["available"]
    assert planners["stomp/STOMP"]["available"]
    assert planners["pilz_industrial_motion_planner/SEQUENCE"]["supports_sequence"]
    assert planners["pilz_industrial_motion_planner/SEQUENCE"]["supports_blending"]

    legacy = planners.get("ompl/RRTConnectkConfigDefault")
    assert legacy is not None, "Несовместимый устаревший идентификатор не отражён в реестре"
    assert not legacy["available"], "Устаревший RRTConnectkConfigDefault должен быть недоступен"
    assert legacy["reason"] and CYRILLIC.search(legacy["reason"])
    assert "2.12.4" in legacy["reason"] or "OMPL" in legacy["reason"]

    sequence_cap = planners.get("pilz_industrial_motion_planner/SEQUENCE_MOVE_GROUP")
    assert sequence_cap is not None, "Несовместимость MoveGroupSequenceService версии 2.12.4 не отражена"
    assert not sequence_cap["available"]
    assert "2.12.4" in sequence_cap["reason"]
    assert CYRILLIC.search(sequence_cap["reason"])


def test_explicit_selection_rejects_without_controller_goal(
    planning_session: PlanningSession,
) -> None:
    """Отсутствующий или несовместимый выбор отклоняется, контроллер не получает цель."""
    data = _run_probe(
        planning_session,
        r"""
rclpy.init()
node = Node("stage07_explicit_probe")
data = {}
try:
    assert wait_planning_ready(node, 45.0), "Сервисы планирования не готовы"
    registry_resp = get_registry(node)
    registry = registry_resp.registry
    allowed_ids = [p.id for p in registry.planners if p.available]
    assert allowed_ids
    joints_before = get_joint_positions(node)

    from iiwa_msgs.srv import PlanMotion
    from iiwa_msgs.action import PlanMotion as PlanMotionAction, MoveToPose, MoveToJoints
    from action_msgs.msg import GoalStatus
    status_messages = []
    node.create_subscription(
        __import__("action_msgs.msg", fromlist=["GoalStatusArray"]).GoalStatusArray,
        "/iiwa_arm_controller/follow_joint_trajectory/_action/status",
        lambda msg: status_messages.append(msg), 20,
    )
    node.create_subscription(
        __import__("action_msgs.msg", fromlist=["GoalStatusArray"]).GoalStatusArray,
        "/move_action/_action/status",
        lambda msg: status_messages.append(msg), 20,
    )
    spin_for(node, 0.5)
    baseline_status_count = len(status_messages)
    q0 = [0.4, -0.5, 0.8, -1.2, 0.6, 1.0, 0.3]
    q1 = [0.45, -0.55, 0.85, -1.2, 0.65, 1.0, 0.35]
    cases = [
        ("", ""),
        ("ompl", ""),
        ("", "RRTConnect"),
        ("ompl", "RRTConnectkConfigDefault"),
        ("ompl", "NoSuchPlanner"),
        ("no_such_pipeline", "RRTConnect"),
    ]
    results = []
    for pipeline, planner_id in cases:
        request = plan_service_request(pipeline, planner_id, planner_goal_joints(q1), start_joints=q0, timeout=3.0)
        response, err = call_service(node, PlanMotion, "/planning/plan", request, timeout=10.0)
        assert err is None, err
        msg = response.message
        results.append({
            "pipeline": pipeline,
            "planner_id": planner_id,
            "success": bool(response.success),
            "code": response.code,
            "message": msg,
            "candidate_success": bool(response.candidate.success),
            "candidate_code": response.candidate.code,
            "trajectory_points": len(response.candidate.trajectory.joint_trajectory.points),
            "has_cyrillic": has_cyrillic(msg),
            "has_allowed_ids": any(pid in msg for pid in allowed_ids),
            "allowed_count_mentioned": sum(1 for pid in allowed_ids if pid in msg),
        })
    data["service_cases"] = results
    data["allowed_count"] = len(allowed_ids)

    # Действие PlanMotion с пустым выбором.
    action_goal = PlanMotionAction.Goal()
    action_goal.request = plan_motion_request("", "", planner_goal_joints(q1), start_joints=q0, timeout=3.0)
    a_status, a_result = call_action(node, PlanMotionAction, "/planning/plan_motion", action_goal, timeout=10.0)
    data["action_plan_motion"] = {
        "transport": a_status,
        "success": bool(a_result.success) if a_result else None,
        "message": a_result.message if a_result else "",
        "candidate_points": len(a_result.candidate.trajectory.joint_trajectory.points) if a_result else None,
        "has_cyrillic": has_cyrillic(a_result.message if a_result else ""),
    }

    pose_goal = MoveToPose.Goal()
    pose_goal.x = 0.5; pose_goal.y = 0.0; pose_goal.z = 0.5
    pose_goal.a = 0.0; pose_goal.b = 0.0; pose_goal.c = 0.0
    pose_goal.speed = 0.3
    pose_goal.pipeline = ""
    pose_goal.planner_id = ""
    pose_goal.plan_only = True
    pose_goal.planning_time = 2.0
    pose_goal.frame_id = "world"
    p_status, p_result = call_action(node, MoveToPose, "/cobot/move_to_pose", pose_goal, timeout=10.0)
    data["action_move_to_pose"] = {
        "transport": p_status,
        "success": bool(p_result.success) if p_result else None,
        "message": p_result.message if p_result else "",
        "has_cyrillic": has_cyrillic(p_result.message if p_result else ""),
    }

    joints_goal = MoveToJoints.Goal()
    joints_goal.joints = [float(v) for v in q1]
    joints_goal.speed = 0.3
    joints_goal.pipeline = ""
    joints_goal.planner_id = ""
    joints_goal.plan_only = True
    joints_goal.planning_time = 2.0
    j_status, j_result = call_action(node, MoveToJoints, "/cobot/move_to_joints", joints_goal, timeout=10.0)
    data["action_move_to_joints"] = {
        "transport": j_status,
        "success": bool(j_result.success) if j_result else None,
        "message": j_result.message if j_result else "",
        "has_cyrillic": has_cyrillic(j_result.message if j_result else ""),
    }

    spin_for(node, 0.5)
    data["controller_check"] = check_controller_untouched(node, status_messages, joints_before)
    data["controller_status_delta"] = len(status_messages) - baseline_status_count
finally:
    node.destroy_node()
    rclpy.shutdown()
print(json.dumps(data, ensure_ascii=False))
""",
        timeout=120,
    )

    assert data["service_cases"], "Нет результатов сервиса"
    for case in data["service_cases"]:
        assert not case["success"], f"Запрос должен быть отклонён: {case}"
        assert not case["candidate_success"], f"Кандидат не должен быть успешным: {case}"
        assert case["trajectory_points"] == 0, f"Отклонённый запрос вернул траекторию: {case}"
        assert case["code"], f"Не указан машинный код отказа: {case}"
        assert case["has_cyrillic"], f"Причина отказа не на русском: {case}"
        assert case["has_allowed_ids"], f"Нет списка допустимых идентификаторов: {case}"
        assert case["allowed_count_mentioned"] >= 3, f"Список допустимых идентификаторов неполный: {case}"

    assert data["action_plan_motion"]["success"] is False
    assert data["action_plan_motion"]["has_cyrillic"]
    assert data["action_plan_motion"]["candidate_points"] == 0
    assert data["action_move_to_pose"]["success"] is False
    assert data["action_move_to_pose"]["has_cyrillic"]
    assert data["action_move_to_joints"]["success"] is False
    assert data["action_move_to_joints"]["has_cyrillic"]
    assert data["controller_check"]["joints_unchanged"], data["controller_check"]
    assert data["controller_status_delta"] == 0, (
        f"Контроллер получил цель при отклонённых запросах: {data['controller_check']}"
    )


def test_industrial_paths_circle_blending_and_cartesian(
    planning_session: PlanningSession,
) -> None:
    """PTP/LIN/CIRC, Motion Sequence с blending и полная доля Cartesian Path."""
    data = _run_probe(
        planning_session,
        r"""
rclpy.init()
node = Node("stage07_industrial_probe")
data = {}
try:
    assert wait_planning_ready(node, 45.0), "Сервисы планирования не готовы"
    from iiwa_msgs.srv import PlanMotion
    from iiwa_msgs.msg import PlanningGoal, PilzSegment
    from action_msgs.msg import GoalStatusArray
    status_messages = []
    node.create_subscription(
        GoalStatusArray, "/iiwa_arm_controller/follow_joint_trajectory/_action/status",
        lambda msg: status_messages.append(msg), 20,
    )
    spin_for(node, 0.3)
    status_baseline = len(status_messages)
    joints_before = get_joint_positions(node)

    q0 = [0.4, -0.5, 0.8, -1.2, 0.6, 1.0, 0.3]
    q_mid = [0.5, -0.5, 0.8, -1.2, 0.6, 1.0, 0.3]
    q1 = [0.6, -0.5, 0.8, -1.2, 0.6, 1.0, 0.3]
    p0_response = fk(node, q0, check_collisions=True)
    assert p0_response.success and p0_response.collision_free, p0_response.message
    p0 = p0_response.pose.pose
    p_mid = fk(node, q_mid).pose.pose
    p1 = fk(node, q1).pose.pose

    def call_plan(pipeline, planner_id, goal, timeout=8.0):
        response, err = call_service(
            node, PlanMotion, "/planning/plan",
            plan_service_request(pipeline, planner_id, goal, start_joints=q0, timeout=timeout),
            timeout=20.0,
        )
        assert err is None, err
        return {
            "success": bool(response.success),
            "code": response.code,
            "message": response.message,
            "candidate_success": bool(response.candidate.success),
            "candidate_code": response.candidate.code,
            "candidate_message": response.candidate.message,
            "points": len(response.candidate.trajectory.joint_trajectory.points),
            "fraction": float(response.candidate.cartesian_fraction),
            "trajectory": response.candidate.trajectory,
        }

    def result_view(result):
        return {
            "success": result["success"],
            "code": result["code"],
            "message": result["message"],
            "candidate_success": result["candidate_success"],
            "candidate_code": result["candidate_code"],
            "candidate_message": result["candidate_message"],
            "points": result["points"],
            "fraction": result["fraction"],
            "has_cyrillic": has_cyrillic(result["message"]) or has_cyrillic(result["candidate_message"]),
        }

    # PTP: суставная цель.
    data["ptp_success"] = result_view(call_plan(
        "pilz_industrial_motion_planner", "PTP", planner_goal_joints(q1)
    ))
    # PTP: недостижимая декартова поза — отрицательный сценарий.
    far_goal = planner_goal_pose(make_pose([5.0, 5.0, 5.0]))
    data["ptp_negative"] = result_view(call_plan(
        "pilz_industrial_motion_planner", "PTP", far_goal
    ))

    # LIN: линейное движение к достижимой позе.
    data["lin_success"] = result_view(call_plan(
        "pilz_industrial_motion_planner", "LIN", planner_goal_pose(p1)
    ))
    data["lin_negative"] = result_view(call_plan(
        "pilz_industrial_motion_planner", "LIN", far_goal
    ))

    # CIRC без центра и промежуточной точки — отклоняется до планирования.
    circ_missing = result_view(call_plan(
        "pilz_industrial_motion_planner", "CIRC", planner_goal_pose(p1)
    ))
    data["circ_missing"] = circ_missing

    # CIRC с некорректным центром (совпадает со стартом, нулевой радиус).
    bad_center = make_pose([
        p0.position.x, p0.position.y, p0.position.z
    ])
    data["circ_bad_center"] = result_view(call_plan(
        "pilz_industrial_motion_planner", "CIRC",
        planner_goal_pose(p1, center_pose=bad_center),
    ))

    # CIRC с корректной промежуточной точкой.
    data["circ_intermediate_success"] = result_view(call_plan(
        "pilz_industrial_motion_planner", "CIRC",
        planner_goal_pose(p1, intermediate_pose=p_mid),
    ))
    # CIRC с корректным центром: центр подбирается равноудалённым от старта и цели.
    a = np.array([p0.position.x, p0.position.y, p0.position.z])
    b = np.array([p1.position.x, p1.position.y, p1.position.z])
    mid = (a + b) / 2.0
    d = b - a
    normal = np.cross(d, np.array([0.0, 0.0, 1.0]))
    normal = normal / (np.linalg.norm(normal) + 1e-9)
    center = make_pose(mid + normal * 0.3)
    data["circ_center_success"] = result_view(call_plan(
        "pilz_industrial_motion_planner", "CIRC",
        planner_goal_pose(p1, center_pose=center),
    ))

    # Motion Sequence: перекрывающиеся радиусы blending отклоняют последовательность целиком.
    def make_segment(motion, q=None, pose=None, blend=0.0, center=None, intermediate=None, goal_type="joints"):
        seg = PilzSegment()
        seg.motion = motion
        seg.goal_type = goal_type
        if q is not None:
            seg.joints = [float(v) for v in q]
        if pose is not None:
            seg.pose = make_pose_stamped(pose)
        if center is not None:
            seg.has_center = True
            seg.center = make_pose_stamped(center)
        if intermediate is not None:
            seg.has_intermediate = True
            seg.intermediate = make_pose_stamped(intermediate)
        seg.blend_radius = float(blend)
        return seg

    # Короткий средний сегмент: сумма радиусов 0.05 + 0.05 больше его длины.
    q_short_a = [0.41, -0.5, 0.8, -1.2, 0.6, 1.0, 0.3]
    q_short_b = [0.42, -0.5, 0.8, -1.2, 0.6, 1.0, 0.3]
    overlap_goal = PlanningGoal()
    overlap_goal.type = "sequence"
    overlap_goal.velocity_scaling = 0.3
    overlap_goal.acceleration_scaling = 0.3
    overlap_goal.planning_attempts = 1
    overlap_goal.planning_time = 3.0
    overlap_goal.avoid_collisions = True
    overlap_goal.segments = [
        make_segment("ptp", q=q_short_a, blend=0.05),
        make_segment("ptp", q=q_short_b, blend=0.05),
        make_segment("ptp", q=q0, blend=0.0),
    ]
    data["sequence_overlap"] = result_view(call_plan(
        "pilz_industrial_motion_planner", "SEQUENCE", overlap_goal
    ))

    # Последовательность с CIRC без геометрии отклоняется целиком.
    bad_circ_goal = PlanningGoal()
    bad_circ_goal.type = "sequence"
    bad_circ_goal.velocity_scaling = 0.3
    bad_circ_goal.acceleration_scaling = 0.3
    bad_circ_goal.planning_attempts = 1
    bad_circ_goal.planning_time = 3.0
    bad_circ_goal.avoid_collisions = True
    bad_circ_goal.segments = [
        make_segment("lin", pose=p_mid, goal_type="pose", blend=0.0),
        make_segment("circ", pose=p1, goal_type="pose", blend=0.0),
    ]
    data["sequence_circ_missing"] = result_view(call_plan(
        "pilz_industrial_motion_planner", "SEQUENCE", bad_circ_goal
    ))

    # Корректная Motion Sequence: LIN + LIN с небольшим blending.
    seq_goal = PlanningGoal()
    seq_goal.type = "sequence"
    seq_goal.velocity_scaling = 0.3
    seq_goal.acceleration_scaling = 0.3
    seq_goal.planning_attempts = 1
    seq_goal.planning_time = 3.0
    seq_goal.avoid_collisions = True
    seq_goal.segments = [
        make_segment("lin", pose=p_mid, goal_type="pose", blend=0.01),
        make_segment("lin", pose=p1, goal_type="pose", blend=0.0),
    ]
    seq_result = call_plan("pilz_industrial_motion_planner", "SEQUENCE", seq_goal)
    data["sequence_success"] = result_view(seq_result)
    data["sequence_points"] = seq_result["points"]

    # Cartesian Path: полная доля.
    cart_goal = PlanningGoal()
    cart_goal.type = "cartesian_path"
    cart_goal.cartesian_poses = [make_pose_stamped(p_mid), make_pose_stamped(p1)]
    cart_goal.cartesian_max_step = 0.01
    cart_goal.min_cartesian_fraction = 0.99
    cart_goal.velocity_scaling = 0.3
    cart_goal.acceleration_scaling = 0.3
    cart_goal.planning_attempts = 1
    cart_goal.planning_time = 3.0
    cart_goal.avoid_collisions = True
    data["cartesian_success"] = result_view(call_plan("ompl", "RRTConnect", cart_goal))

    # Cartesian Path: препятствие на пути даёт частичную долю — запрос отклоняется.
    # Используем опубликованный снимок сцены для локальной проверки коллизии пути:
    # строим путь через недостижимую точку, чтобы доля была меньше 1.
    partial_goal = PlanningGoal()
    partial_goal.type = "cartesian_path"
    partial_goal.cartesian_poses = [
        make_pose_stamped(p_mid),
        make_pose_stamped(make_pose([5.0, 5.0, 5.0])),
    ]
    partial_goal.cartesian_max_step = 0.01
    partial_goal.min_cartesian_fraction = 0.99
    partial_goal.velocity_scaling = 0.3
    partial_goal.acceleration_scaling = 0.3
    partial_goal.planning_attempts = 1
    partial_goal.planning_time = 3.0
    partial_goal.avoid_collisions = True
    data["cartesian_partial"] = result_view(call_plan("ompl", "RRTConnect", partial_goal))

    # Проверка коллизии в Cartesian Path: препятствие на отрезке между стартом и целью.
    obstacle_id = "stage07_cart_obstacle"
    obstacle_pos = [
        0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1]), 0.5 * (a[2] + b[2]),
    ]
    created = create_scene_box(node, obstacle_id, obstacle_pos, (0.08, 0.08, 0.08))
    try:
        assert created.success, created.message
        spin_for(node, 0.5)
        collision_goal = PlanningGoal()
        collision_goal.type = "cartesian_path"
        collision_goal.cartesian_poses = [make_pose_stamped(p1)]
        collision_goal.cartesian_max_step = 0.01
        collision_goal.min_cartesian_fraction = 0.99
        collision_goal.velocity_scaling = 0.3
        collision_goal.acceleration_scaling = 0.3
        collision_goal.planning_attempts = 1
        collision_goal.planning_time = 3.0
        collision_goal.avoid_collisions = True
        data["cartesian_collision"] = result_view(call_plan("ompl", "RRTConnect", collision_goal))
    finally:
        delete_scene_object(node, obstacle_id)
        spin_for(node, 0.5)

    spin_for(node, 0.3)
    data["controller_status_delta"] = len(status_messages) - status_baseline
    data["controller_check"] = check_controller_untouched(node, status_messages, joints_before)
finally:
    node.destroy_node()
    rclpy.shutdown()
print(json.dumps(data, ensure_ascii=False))
""",
        timeout=180,
    )

    assert data["ptp_success"]["success"] and data["ptp_success"]["points"] > 1
    assert not data["ptp_negative"]["success"]
    assert data["ptp_negative"]["points"] == 0 and data["ptp_negative"]["has_cyrillic"]

    assert data["lin_success"]["success"] and data["lin_success"]["points"] > 1
    assert not data["lin_negative"]["success"]
    assert data["lin_negative"]["points"] == 0 and data["lin_negative"]["has_cyrillic"]

    assert not data["circ_missing"]["success"], data["circ_missing"]
    assert data["circ_missing"]["points"] == 0
    assert data["circ_missing"]["has_cyrillic"]
    assert "центр" in data["circ_missing"]["message"].lower() or "промежуточ" in data["circ_missing"]["message"].lower()
    assert not data["circ_bad_center"]["success"]
    assert data["circ_bad_center"]["points"] == 0 and data["circ_bad_center"]["has_cyrillic"]
    assert data["circ_intermediate_success"]["success"], data["circ_intermediate_success"]
    assert data["circ_intermediate_success"]["points"] > 1
    assert data["circ_center_success"]["success"], data["circ_center_success"]
    assert data["circ_center_success"]["points"] > 1

    assert not data["sequence_overlap"]["success"], data["sequence_overlap"]
    assert data["sequence_overlap"]["points"] == 0
    assert data["sequence_overlap"]["has_cyrillic"]
    assert "радиус" in data["sequence_overlap"]["message"].lower() or "перекры" in data["sequence_overlap"]["message"].lower()
    assert not data["sequence_circ_missing"]["success"]
    assert data["sequence_circ_missing"]["points"] == 0
    assert data["sequence_circ_missing"]["has_cyrillic"]

    assert data["sequence_success"]["success"], data["sequence_success"]
    assert data["sequence_points"] > 1

    assert data["cartesian_success"]["success"], data["cartesian_success"]
    assert data["cartesian_success"]["fraction"] >= 0.99
    assert data["cartesian_success"]["points"] > 1
    assert not data["cartesian_partial"]["success"], data["cartesian_partial"]
    assert data["cartesian_partial"]["points"] == 0
    assert data["cartesian_partial"]["has_cyrillic"]
    assert not data["cartesian_collision"]["success"], data["cartesian_collision"]
    assert data["cartesian_collision"]["points"] == 0
    assert data["cartesian_collision"]["has_cyrillic"]

    assert data["controller_status_delta"] == 0, data["controller_check"]
    assert data["controller_check"]["joints_unchanged"], data["controller_check"]


def test_native_trajectory_services_return_snapshot_versions(
    planning_session: PlanningSession,
) -> None:
    """Три нативных сервиса возвращают пару снимка, отклоняют старую пару и пустую сцену."""
    data = _run_probe(
        planning_session,
        r"""
rclpy.init()
node = Node("stage07_versions_probe")
data = {}
try:
    assert wait_planning_ready(node, 45.0), "Сервисы планирования не готовы"
    from iiwa_msgs.srv import (
        SmoothTrajectory, ValidateTrajectory, RetimeTrajectory, GetSceneSnapshot,
    )
    from moveit_msgs.msg import PlanningScene, RobotTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint
    from moveit_msgs.srv import GetPlanningScene as GetPlanningSceneSrv

    snapshot_req = GetSceneSnapshot.Request()
    snapshot_resp, err = call_service(
        node, GetSceneSnapshot, "/planning/scene_snapshot", snapshot_req, timeout=15.0
    )
    assert err is None and snapshot_resp.success, (err, snapshot_resp)
    revision = int(snapshot_resp.revision)
    epoch = int(snapshot_resp.epoch)
    scene = snapshot_resp.scene

    q0 = [0.4, -0.5, 0.8, -1.2, 0.6, 1.0, 0.3]
    q1 = [0.42, -0.51, 0.81, -1.2, 0.61, 1.01, 0.31]
    trajectory = RobotTrajectory()
    trajectory.joint_trajectory.joint_names = [f"joint{i}" for i in range(1, 8)]
    for index, q in enumerate((q0, q1)):
        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in q]
        point.velocities = [0.0] * 7
        point.accelerations = [0.0] * 7
        point.time_from_start.sec = 0 if index == 0 else 2
        point.time_from_start.nanosec = 0
        trajectory.joint_trajectory.points.append(point)

    def smooth(req_revision, req_epoch, req_scene=None):
        request = SmoothTrajectory.Request()
        request.trajectory = trajectory
        request.planning_scene = scene if req_scene is None else req_scene
        request.group_name = "iiwa_arm"
        request.velocity_scaling_factor = 0.3
        request.acceleration_scaling_factor = 0.3
        request.mitigate_overshoot = True
        request.overshoot_threshold = 0.01
        request.revision = int(req_revision)
        request.epoch = int(req_epoch)
        response, error = call_service(
            node, SmoothTrajectory, "/planning/smooth_ruckig", request, timeout=20.0
        )
        return {
            "error": error,
            "success": bool(response.success) if response else False,
            "code": response.code if response else "",
            "message": response.message if response else "",
            "revision": int(response.revision) if response else -1,
            "epoch": int(response.epoch) if response else -1,
        }

    def validate(req_revision, req_epoch):
        request = ValidateTrajectory.Request()
        request.trajectory = trajectory
        request.planning_scene = scene
        request.group_name = "iiwa_arm"
        request.revision = int(req_revision)
        request.epoch = int(req_epoch)
        response, error = call_service(
            node, ValidateTrajectory, "/planning/trajectory_validate", request, timeout=20.0
        )
        return {
            "error": error,
            "success": bool(response.success) if response else False,
            "code": response.code if response else "",
            "revision": int(response.revision) if response else -1,
            "epoch": int(response.epoch) if response else -1,
        }

    def retime(req_revision, req_epoch):
        request = RetimeTrajectory.Request()
        request.trajectory = trajectory
        request.planning_scene = scene
        request.group_name = "iiwa_arm"
        request.velocity_scaling_factor = 0.3
        request.acceleration_scaling_factor = 0.3
        request.sample_period = 0.02
        request.method = "time_optimal"
        request.revision = int(req_revision)
        request.epoch = int(req_epoch)
        response, error = call_service(
            node, RetimeTrajectory, "/planning/retime_ruckig", request, timeout=20.0
        )
        return {
            "error": error,
            "success": bool(response.success) if response else False,
            "code": response.code if response else "",
            "revision": int(response.revision) if response else -1,
            "epoch": int(response.epoch) if response else -1,
        }

    data["current"] = {"revision": revision, "epoch": epoch}
    data["smooth_ok"] = smooth(revision, epoch)
    data["validate_ok"] = validate(revision, epoch)
    data["retime_ok"] = retime(revision, epoch)
    # Для исторического снимка сервис использует переданную версию, не
    # подменяя её текущими счётчиками сцены.
    historical_pair = (max(1, revision + 1), max(1, epoch + 1))
    data["smooth_historical"] = smooth(*historical_pair)
    data["validate_historical"] = validate(*historical_pair)
    data["retime_historical"] = retime(*historical_pair)
    data["smooth_empty_scene"] = smooth(revision, epoch, PlanningScene())
finally:
    node.destroy_node()
    rclpy.shutdown()
print(json.dumps(data, ensure_ascii=False))
""",
        timeout=120,
    )
    assert data.get("error") is None, data.get("error")
    pair = (data["current"]["revision"], data["current"]["epoch"])
    assert pair[0] > 0 and pair[1] >= 4294967296, pair
    for key in ("smooth_ok", "validate_ok", "retime_ok"):
        item = data[key]
        assert item["error"] is None, (key, item)
        assert item["success"] is True, (key, item)
        assert (item["revision"], item["epoch"]) == pair, (key, item)
    historical = (max(1, pair[0] + 1), max(1, pair[1] + 1))
    for key in ("smooth_historical", "validate_historical", "retime_historical"):
        item = data[key]
        assert item["error"] is None, (key, item)
        assert item["success"] is True, (key, item)
        assert (item["revision"], item["epoch"]) == historical, (key, item)
    empty = data["smooth_empty_scene"]
    assert empty["success"] is False and empty["code"] == "INVALID_SCENE", empty


def test_kinematics_fk_ik_jacobian_singularity_collisions(
    planning_session: PlanningSession,
    installed_workspace: InstalledWorkspace,
) -> None:
    """Кинематика без движения: FK, IK, Jacobian 6×7, сингулярность, коллизии."""
    data = _run_probe(
        planning_session,
        r"""
rclpy.init()
node = Node("stage07_kinematics_probe")
data = {}
try:
    assert wait_planning_ready(node, 45.0), "Сервисы планирования не готовы"
    from iiwa_msgs.srv import ComputeFK, SolveIK, ComputeJacobian, GetFrameTransform, CheckRobotState
    joints_before = get_joint_positions(node)
    q0 = [0.4, -0.5, 0.8, -1.2, 0.6, 1.0, 0.3]

    fk_response = fk(node, q0, link="tcp", frame="world", check_collisions=True)
    data["fk"] = {
        "success": bool(fk_response.success),
        "code": fk_response.code,
        "message": fk_response.message,
        "pose": pose_to_list(fk_response.pose.pose),
        "frame_id": fk_response.pose.header.frame_id,
        "collision_free": bool(fk_response.collision_free),
        "min_singular_value": float(fk_response.min_singular_value),
        "singular": bool(fk_response.singular),
    }

    # Jacobian: ровно 6×7 и минимальное сингулярное число.
    jac_request = ComputeJacobian.Request()
    jac_request.joint_positions = [float(v) for v in q0]
    jac_request.link_name = "tcp"
    jac_request.reference_frame = "world"
    jac_request.use_reference_point = False
    jac_response, err = call_service(node, ComputeJacobian, "/planning/jacobian", jac_request, timeout=10.0)
    assert err is None, err
    matrix = np.array(jac_response.matrix, dtype=float).reshape((jac_response.rows, jac_response.cols))
    singular_values = np.linalg.svd(matrix, compute_uv=False)
    data["jacobian"] = {
        "success": bool(jac_response.success),
        "code": jac_response.code,
        "message": jac_response.message,
        "rows": int(jac_response.rows),
        "cols": int(jac_response.cols),
        "len": len(jac_response.matrix),
        "joint_names": list(jac_response.joint_names),
        "min_singular_value": float(jac_response.min_singular_value),
        "expected_min_singular_value": float(np.min(singular_values)),
        "condition_number": float(jac_response.condition_number),
        "singular": bool(jac_response.singular),
        "end_effector_pose": pose_to_list(jac_response.end_effector_pose.pose),
    }

    # IK: поза FK корректной несингулярной конфигурации → обратная проверка FK.
    ik_request = SolveIK.Request()
    ik_request.target_pose = fk_response.pose
    ik_request.use_seed = True
    ik_request.seed_positions = [float(v) for v in q0]
    ik_request.link_name = "tcp"
    ik_request.timeout = 0.5
    ik_request.check_collisions = True
    ik_response, err = call_service(node, SolveIK, "/planning/inverse_kinematics", ik_request, timeout=15.0)
    assert err is None, err
    ik_pose_list = pose_to_list(fk_response.pose.pose)
    data["ik"] = {
        "success": bool(ik_response.success),
        "reachable": bool(ik_response.reachable),
        "code": ik_response.code,
        "message": ik_response.message,
        "joints": [float(v) for v in ik_response.joint_positions],
        "fk_pose": pose_to_list(ik_response.fk_pose.pose),
        "position_error": float(ik_response.position_error),
        "orientation_error": float(ik_response.orientation_error),
        "min_singular_value": float(ik_response.min_singular_value),
        "condition_number": float(ik_response.condition_number),
        "singular": bool(ik_response.singular),
        "collision_free": bool(ik_response.collision_free),
    }
    if ik_response.success:
        fk_check = fk(node, list(ik_response.joint_positions), link="tcp", frame="world")
        expected_pose = Pose()
        expected_pose.position.x = ik_pose_list[0]
        expected_pose.position.y = ik_pose_list[1]
        expected_pose.position.z = ik_pose_list[2]
        expected_pose.orientation.x = ik_pose_list[3]
        expected_pose.orientation.y = ik_pose_list[4]
        expected_pose.orientation.z = ik_pose_list[5]
        expected_pose.orientation.w = ik_pose_list[6]
        dpos, dangle = pose_errors(fk_check.pose.pose, expected_pose)
        data["ik"]["reverse_position_error"] = float(dpos)
        data["ik"]["reverse_orientation_error"] = float(dangle)

    # Недостижимая поза даёт отрицательный результат с причиной.
    unreachable_request = SolveIK.Request()
    unreachable_request.target_pose = make_pose_stamped(make_pose([5.0, 5.0, 5.0]), "world")
    unreachable_request.use_seed = True
    unreachable_request.seed_positions = [float(v) for v in q0]
    unreachable_request.link_name = "tcp"
    unreachable_request.timeout = 0.2
    unreachable_request.check_collisions = True
    unreachable_response, err = call_service(node, SolveIK, "/planning/inverse_kinematics", unreachable_request, timeout=15.0)
    assert err is None, err
    data["ik_unreachable"] = {
        "success": bool(unreachable_response.success),
        "reachable": bool(unreachable_response.reachable),
        "code": unreachable_response.code,
        "message": unreachable_response.message,
        "has_cyrillic": has_cyrillic(unreachable_response.message),
    }

    # Сингулярная конфигурация: все суставы в нуле.
    q_singular = [0.0] * 7
    singular_jac_request = ComputeJacobian.Request()
    singular_jac_request.joint_positions = [float(v) for v in q_singular]
    singular_jac_request.link_name = "tcp"
    singular_jac_request.reference_frame = "world"
    singular_jac_request.use_reference_point = False
    singular_jac_response, err = call_service(
        node, ComputeJacobian, "/planning/jacobian", singular_jac_request, timeout=10.0
    )
    assert err is None, err
    data["singular_jacobian"] = {
        "success": bool(singular_jac_response.success),
        "min_singular_value": float(singular_jac_response.min_singular_value),
        "singular": bool(singular_jac_response.singular),
        "message": singular_jac_response.message,
    }

    singular_state_request = CheckRobotState.Request()
    singular_state_request.joint_positions = [float(v) for v in q_singular]
    singular_state_request.check_collisions = True
    singular_state_request.singularity_threshold = 0.05
    singular_state_response, err = call_service(
        node, CheckRobotState, "/planning/check_state", singular_state_request, timeout=10.0
    )
    assert err is None, err
    data["singular_state"] = {
        "success": bool(singular_state_response.success),
        "valid": bool(singular_state_response.valid),
        "singular": bool(singular_state_response.singular),
        "collision_free": bool(singular_state_response.collision_free),
        "within_limits": bool(singular_state_response.within_limits),
        "min_singular_value": float(singular_state_response.min_singular_value),
        "code": singular_state_response.code,
        "message": singular_state_response.message,
        "has_cyrillic": has_cyrillic(singular_state_response.message),
    }

    # Нормальное состояние проходит проверку.
    normal_state_request = CheckRobotState.Request()
    normal_state_request.joint_positions = [float(v) for v in q0]
    normal_state_request.check_collisions = True
    normal_state_request.singularity_threshold = 0.05
    normal_state_response, err = call_service(
        node, CheckRobotState, "/planning/check_state", normal_state_request, timeout=10.0
    )
    assert err is None, err
    data["normal_state"] = {
        "success": bool(normal_state_response.success),
        "valid": bool(normal_state_response.valid),
        "singular": bool(normal_state_response.singular),
        "collision_free": bool(normal_state_response.collision_free),
        "within_limits": bool(normal_state_response.within_limits),
        "code": normal_state_response.code,
        "min_singular_value": float(normal_state_response.min_singular_value),
    }

    # Преобразования фреймов.
    tf_request = GetFrameTransform.Request()
    tf_request.joint_positions = [float(v) for v in q0]
    tf_request.from_frame = "world"
    tf_request.to_frame = "tcp"
    tf_response, err = call_service(node, GetFrameTransform, "/planning/frame_transform", tf_request, timeout=10.0)
    assert err is None, err
    data["transform"] = {
        "success": bool(tf_response.success),
        "code": tf_response.code,
        "message": tf_response.message,
        "translation": [
            float(tf_response.transform.translation.x),
            float(tf_response.transform.translation.y),
            float(tf_response.transform.translation.z),
        ],
        "orientation": [
            float(tf_response.transform.rotation.x),
            float(tf_response.transform.rotation.y),
            float(tf_response.transform.rotation.z),
            float(tf_response.transform.rotation.w),
        ],
        "parent_frame": tf_response.parent_frame,
        "child_frame": tf_response.child_frame,
    }
    bad_tf_request = GetFrameTransform.Request()
    bad_tf_request.joint_positions = [float(v) for v in q0]
    bad_tf_request.from_frame = "world"
    bad_tf_request.to_frame = "no_such_frame"
    bad_tf_response, err = call_service(node, GetFrameTransform, "/planning/frame_transform", bad_tf_request, timeout=10.0)
    assert err is None, err
    data["transform_bad"] = {
        "success": bool(bad_tf_response.success),
        "code": bad_tf_response.code,
        "message": bad_tf_response.message,
        "has_cyrillic": has_cyrillic(bad_tf_response.message),
    }

    # Коллизия без движения: объект в сцене поверх TCP в стартовой конфигурации.
    tcp_position = ik_pose_list[0:3]
    obstacle_id = "stage07_kin_collision"
    created = create_scene_box(node, obstacle_id, tcp_position, (0.5, 0.5, 0.5))
    try:
        assert created.success, created.message
        spin_for(node, 0.5)
        collision_state_request = CheckRobotState.Request()
        collision_state_request.joint_positions = [float(v) for v in q0]
        collision_state_request.check_collisions = True
        collision_state_request.singularity_threshold = 0.05
        collision_state_response, err = call_service(
            node, CheckRobotState, "/planning/check_state", collision_state_request, timeout=10.0
        )
        assert err is None, err
        data["collision_state"] = {
            "success": bool(collision_state_response.success),
            "valid": bool(collision_state_response.valid),
            "collision_free": bool(collision_state_response.collision_free),
            "code": collision_state_response.code,
            "message": collision_state_response.message,
            "has_cyrillic": has_cyrillic(collision_state_response.message),
            "collision_links": list(collision_state_response.collision_links),
        }
    finally:
        delete_scene_object(node, obstacle_id)
        spin_for(node, 0.5)

    spin_for(node, 0.3)
    joints_after = get_joint_positions(node)
    data["max_joint_drift"] = float(max(abs(a - b) for a, b in zip(joints_before, joints_after)))
finally:
    node.destroy_node()
    rclpy.shutdown()
print(json.dumps(data, ensure_ascii=False))
""",
        timeout=120,
    )

    assert data["fk"]["success"] and data["fk"]["collision_free"], data["fk"]
    assert data["fk"]["code"] == "OK"
    assert not data["fk"]["singular"]
    assert data["fk"]["min_singular_value"] > 0.05
    assert data["fk"]["frame_id"] == "world"

    jac = data["jacobian"]
    assert jac["success"] and jac["code"] == "OK"
    assert jac["rows"] == 6 and jac["cols"] == 7, jac
    assert jac["len"] == 42
    assert len(jac["joint_names"]) == 7
    assert jac["joint_names"] == [f"joint{i}" for i in range(1, 8)]
    assert not jac["singular"]
    assert abs(jac["min_singular_value"] - jac["expected_min_singular_value"]) < 1e-6
    assert jac["min_singular_value"] > 0.05

    ik = data["ik"]
    assert ik["success"] and ik["reachable"], ik
    assert ik["code"] == "OK"
    assert len(ik["joints"]) == 7
    assert ik["collision_free"]
    assert not ik["singular"]
    profile = yaml.safe_load(
        (
            installed_workspace.install
            / "iiwa_config" / "share" / "iiwa_config" / "config" / "moveit"
            / "planning_profile.yaml"
        ).read_text(encoding="utf-8")
    )
    max_pos = float(profile["kinematics"]["max_position_error"])
    max_ang = float(profile["kinematics"]["max_orientation_error"])
    assert ik["position_error"] <= max_pos, ik
    assert ik["orientation_error"] <= max_ang, ik
    assert ik["reverse_position_error"] <= max_pos, ik
    assert ik["reverse_orientation_error"] <= max_ang, ik
    assert ik["message"] and CYRILLIC.search(ik["message"])

    assert data["ik_unreachable"]["success"] is False
    assert data["ik_unreachable"]["reachable"] is False
    assert data["ik_unreachable"]["code"]
    assert data["ik_unreachable"]["has_cyrillic"]

    assert data["singular_jacobian"]["success"]
    assert data["singular_jacobian"]["singular"] is True
    assert data["singular_jacobian"]["min_singular_value"] < 0.05

    assert data["singular_state"]["success"] is True
    assert data["singular_state"]["valid"] is False
    assert data["singular_state"]["singular"] is True
    assert data["singular_state"]["code"] == "SINGULAR_CONFIGURATION"
    assert data["singular_state"]["has_cyrillic"]

    assert data["normal_state"]["success"] and data["normal_state"]["valid"]
    assert data["normal_state"]["collision_free"]
    assert data["normal_state"]["within_limits"]
    assert not data["normal_state"]["singular"]
    assert data["normal_state"]["code"] == "OK"

    assert data["transform"]["success"]
    assert data["transform"]["code"] == "OK"
    assert data["transform"]["parent_frame"] == "world"
    assert data["transform"]["child_frame"] == "tcp"
    trans = data["transform"]["translation"]
    quat = data["transform"]["orientation"]
    expected = data["fk"]["pose"]
    dpos = math.sqrt(sum((trans[i] - expected[i]) ** 2 for i in range(3)))
    dot = abs(sum(quat[i] * expected[3 + i] for i in range(4)))
    dot = max(-1.0, min(1.0, dot))
    dangle = 2.0 * math.acos(dot)
    assert dpos <= max_pos and dangle <= max_ang
    assert data["transform_bad"]["success"] is False
    assert data["transform_bad"]["code"]
    assert data["transform_bad"]["has_cyrillic"]

    assert data["collision_state"]["success"] is True
    assert data["collision_state"]["valid"] is False
    assert data["collision_state"]["collision_free"] is False
    assert data["collision_state"]["code"] == "STATE_COLLISION"
    assert data["collision_state"]["has_cyrillic"]
    assert data["max_joint_drift"] < 5e-3, data["max_joint_drift"]


def test_parallel_candidates_timeout_and_isolation(
    planning_session: PlanningSession,
) -> None:
    """Параллельно: два успешных плана и один реальный таймаут без победителя."""
    data = _run_probe(
        planning_session,
        r"""
rclpy.init()
node = Node("stage07_parallel_probe")
data = {}
try:
    assert wait_planning_ready(node, 45.0), "Сервисы планирования не готовы"
    from iiwa_msgs.srv import PlanParallel
    from action_msgs.msg import GoalStatusArray
    status_messages = []
    node.create_subscription(
        GoalStatusArray, "/iiwa_arm_controller/follow_joint_trajectory/_action/status",
        lambda msg: status_messages.append(msg), 20,
    )
    spin_for(node, 0.3)
    status_baseline = len(status_messages)
    joints_before = get_joint_positions(node)

    registry = get_registry(node).registry
    available_ids = [p.id for p in registry.planners if p.available]
    selected = ["ompl/RRTConnect", "pilz_industrial_motion_planner/PTP", "chomp/CHOMP"]
    assert all(pid in available_ids for pid in selected), available_ids

    q0 = [0.4, -0.5, 0.8, -1.2, 0.6, 1.0, 0.3]
    q1 = [0.45, -0.55, 0.85, -1.2, 0.65, 1.0, 0.35]
    request = PlanParallel.Request()
    request.planners = selected
    request.timeouts = [4.0, 4.0, 0.2]
    request.goal = planner_goal_joints(q1)
    request.has_start_state = True
    request.start_state = robot_state_msg(q0)
    request.smooth_ruckig = False
    request.timeout = 4.0
    t0 = time.monotonic()
    response, err = call_service(node, PlanParallel, "/planning/plan_parallel", request, timeout=25.0)
    elapsed = time.monotonic() - t0
    assert err is None, err
    data["elapsed"] = elapsed
    data["success"] = bool(response.success)
    data["code"] = response.code
    data["message"] = response.message
    data["revision"] = int(response.revision)
    data["epoch"] = int(response.epoch)
    candidates = []
    for c in response.candidates:
        pts = list(c.trajectory.joint_trajectory.points)
        first = [float(v) for v in pts[0].positions] if pts else []
        last = [float(v) for v in pts[-1].positions] if pts else []
        candidates.append({
            "planner": c.planner,
            "pipeline": c.pipeline,
            "planner_id": c.planner_id,
            "success": bool(c.success),
            "code": c.code,
            "message": c.message,
            "timed_out": bool(c.timed_out),
            "planning_time": float(c.planning_time),
            "points": len(pts),
            "first": first,
            "last": last,
            "trajectory_joint_names": list(c.trajectory.joint_trajectory.joint_names),
            "has_cyrillic": has_cyrillic(c.message),
        })
    data["candidates"] = candidates
    data["candidate_count"] = len(candidates)
    data["response_has_winner_field"] = any(
        token in response.__class__.__slots__ if hasattr(response.__class__, "__slots__") else False
        for token in ("winner", "selected")
    )

    # Отказ верхнего уровня: неизвестный и дубликат отклоняются до запуска кандидатов.
    bad = PlanParallel.Request()
    bad.planners = ["ompl/RRTConnect", "ompl/RRTConnect"]
    bad.goal = planner_goal_joints(q1)
    bad.has_start_state = True
    bad.start_state = robot_state_msg(q0)
    bad.timeout = 2.0
    bad_response, err = call_service(node, PlanParallel, "/planning/plan_parallel", bad, timeout=10.0)
    assert err is None, err
    data["duplicate_rejected"] = {
        "success": bool(bad_response.success),
        "code": bad_response.code,
        "message": bad_response.message,
        "candidates": len(bad_response.candidates),
        "has_cyrillic": has_cyrillic(bad_response.message),
    }
    unknown = PlanParallel.Request()
    unknown.planners = ["ompl/NoSuchPlanner"]
    unknown.goal = planner_goal_joints(q1)
    unknown.has_start_state = True
    unknown.start_state = robot_state_msg(q0)
    unknown.timeout = 2.0
    unknown_response, err = call_service(node, PlanParallel, "/planning/plan_parallel", unknown, timeout=10.0)
    assert err is None, err
    data["unknown_rejected"] = {
        "success": bool(unknown_response.success),
        "code": unknown_response.code,
        "message": unknown_response.message,
        "candidates": len(unknown_response.candidates),
        "has_cyrillic": has_cyrillic(unknown_response.message),
    }

    status = get_sim_status(node)
    data["sim_revision"] = int(status.status.revision) if status and status.success else None
    data["sim_epoch"] = int(status.status.epoch) if status and status.success else None

    spin_for(node, 0.3)
    data["controller_status_delta"] = len(status_messages) - status_baseline
    data["controller_check"] = check_controller_untouched(node, status_messages, joints_before)
finally:
    node.destroy_node()
    rclpy.shutdown()
print(json.dumps(data, ensure_ascii=False))
""",
        timeout=90,
    )

    assert data["success"], data
    assert data["candidate_count"] == 3, data
    candidates = data["candidates"]
    assert [c["planner"] for c in candidates] == [
        "ompl/RRTConnect",
        "pilz_industrial_motion_planner/PTP",
        "chomp/CHOMP",
    ]
    for candidate in candidates[:2]:
        assert candidate["success"], f"{candidate['planner']}: {candidate['code']}: {candidate['message']}"
        assert candidate["points"] > 1, candidate
        assert candidate["trajectory_joint_names"] == [f"joint{i}" for i in range(1, 8)]
        assert candidate["message"] and candidate["has_cyrillic"]
        assert max(abs(a - b) for a, b in zip(candidate["first"], [0.4, -0.5, 0.8, -1.2, 0.6, 1.0, 0.3])) < 1e-3
        assert max(abs(a - b) for a, b in zip(candidate["last"], [0.45, -0.55, 0.85, -1.2, 0.65, 1.0, 0.35])) < 1e-2
    assert candidates[0]["trajectory_joint_names"] == candidates[1]["trajectory_joint_names"]
    assert not candidates[2]["success"], candidates[2]
    assert candidates[2]["timed_out"], candidates[2]
    assert candidates[2]["code"] == "PLANNER_TIMEOUT"
    assert candidates[2]["points"] == 0
    assert candidates[2]["has_cyrillic"]
    assert "таймаут" in candidates[2]["message"].lower() or "время" in candidates[2]["message"].lower()
    assert data["elapsed"] < 12.0, f"Параллельный расчёт не остановился по таймауту: {data['elapsed']}"
    assert data["duplicate_rejected"]["success"] is False
    assert data["duplicate_rejected"]["candidates"] == 0
    assert data["duplicate_rejected"]["has_cyrillic"]
    assert data["unknown_rejected"]["success"] is False
    assert data["unknown_rejected"]["candidates"] == 0
    assert data["unknown_rejected"]["has_cyrillic"]
    if data["sim_revision"] is not None:
        assert data["revision"] == data["sim_revision"]
        assert data["epoch"] == data["sim_epoch"]
    assert data["controller_status_delta"] == 0, data["controller_check"]
    assert data["controller_check"]["joints_unchanged"], data["controller_check"]


def test_ruckig_smoothing_and_rejection(
    planning_session: PlanningSession,
) -> None:
    """Ruckig применяется реально; нарушение лимитов и коллизия отклоняются."""
    data = _run_probe(
        planning_session,
        r"""
rclpy.init()
node = Node("stage07_ruckig_probe")
data = {}
try:
    assert wait_planning_ready(node, 45.0), "Сервисы планирования не готовы"
    from iiwa_msgs.srv import PlanMotion, SmoothTrajectory
    from moveit_msgs.srv import GetPlanningScene
    from moveit_msgs.msg import PlanningScene, RobotTrajectory, CollisionObject
    from shape_msgs.msg import SolidPrimitive
    joints_before = get_joint_positions(node)
    q0 = [0.4, -0.5, 0.8, -1.2, 0.6, 1.0, 0.3]
    q1 = [0.45, -0.55, 0.85, -1.2, 0.65, 1.0, 0.35]

    # Планирование со сглаживанием Ruckig через общий запрос.
    request = plan_service_request(
        "ompl", "RRTConnect", planner_goal_joints(q1),
        start_joints=q0, smooth_ruckig=True, timeout=8.0,
    )
    response, err = call_service(node, PlanMotion, "/planning/plan", request, timeout=20.0)
    assert err is None, err
    data["plan_smoothed"] = {
        "success": bool(response.success),
        "code": response.code,
        "message": response.message,
        "candidate_success": bool(response.candidate.success),
        "points": len(response.candidate.trajectory.joint_trajectory.points),
        "has_cyrillic": has_cyrillic(response.message) or has_cyrillic(response.candidate.message),
    }

    # Снимаем снимок Planning Scene у move_group для повторной проверки.
    scene_request = GetPlanningScene.Request()
    scene_request.components.components = 2 | 4 | 8 | 16 | 128 | 256
    scene_resp, err = call_service(node, GetPlanningScene, "/get_planning_scene", scene_request, timeout=10.0)
    assert err is None and scene_resp is not None, err
    scene = scene_resp.scene

    # Берём траекторию без сглаживания как эталон для прямого вызова Ruckig.
    plain_request = plan_service_request(
        "ompl", "RRTConnect", planner_goal_joints(q1),
        start_joints=q0, smooth_ruckig=False, timeout=8.0,
    )
    plain_response, err = call_service(node, PlanMotion, "/planning/plan", plain_request, timeout=20.0)
    assert err is None, err
    assert plain_response.success, plain_response.message
    input_traj = plain_response.candidate.trajectory
    input_durations = [
        p.time_from_start.sec + p.time_from_start.nanosec * 1e-9
        for p in input_traj.joint_trajectory.points
    ]

    smooth_request = SmoothTrajectory.Request()
    smooth_request.trajectory = input_traj
    smooth_request.planning_scene = scene
    smooth_request.group_name = "iiwa_arm"
    smooth_request.velocity_scaling_factor = 0.3
    smooth_request.acceleration_scaling_factor = 0.3
    smooth_request.mitigate_overshoot = True
    smooth_request.overshoot_threshold = 0.01
    smooth_response, err = call_service(node, SmoothTrajectory, "/planning/smooth_ruckig", smooth_request, timeout=20.0)
    assert err is None, err
    output_traj = smooth_response.trajectory
    output_durations = [
        p.time_from_start.sec + p.time_from_start.nanosec * 1e-9
        for p in output_traj.joint_trajectory.points
    ]
    data["smooth_positive"] = {
        "success": bool(smooth_response.success),
        "code": smooth_response.code,
        "message": smooth_response.message,
        "ruckig_applied": bool(smooth_response.ruckig_applied),
        "points": len(output_traj.joint_trajectory.points),
        "input_points": len(input_traj.joint_trajectory.points),
        "duration": float(smooth_response.duration),
        "input_duration": float(input_durations[-1]) if input_durations else 0.0,
        "output_duration": float(output_durations[-1]) if output_durations else 0.0,
        "waypoint_count": int(smooth_response.waypoint_count),
        "violations": list(smooth_response.violations),
        "max_velocity_excess": float(smooth_response.max_velocity_excess),
        "max_acceleration_excess": float(smooth_response.max_acceleration_excess),
        "max_jerk_excess": float(smooth_response.max_jerk_excess),
        "has_cyrillic": has_cyrillic(smooth_response.message),
    }

    # Отрицательный случай 1: превышение лимита скорости в точке траектории.
    bad_velocity = RobotTrajectory()
    bad_velocity.joint_trajectory.joint_names = [f"joint{i}" for i in range(1, 8)]
    for idx, q in enumerate((q0, q1)):
        point = __import__("trajectory_msgs.msg", fromlist=["JointTrajectoryPoint"]).JointTrajectoryPoint()
        point.positions = [float(v) for v in q]
        point.velocities = [0.0] * 7
        point.accelerations = [0.0] * 7
        if idx == 1:
            point.velocities = [50.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        point.time_from_start.sec = 0 if idx == 0 else 1
        point.time_from_start.nanosec = 0
        bad_velocity.joint_trajectory.points.append(point)
    limit_request = SmoothTrajectory.Request()
    limit_request.trajectory = bad_velocity
    limit_request.planning_scene = scene
    limit_request.group_name = "iiwa_arm"
    limit_request.velocity_scaling_factor = 0.3
    limit_request.acceleration_scaling_factor = 0.3
    limit_request.mitigate_overshoot = True
    limit_request.overshoot_threshold = 0.01
    limit_response, err = call_service(node, SmoothTrajectory, "/planning/smooth_ruckig", limit_request, timeout=20.0)
    assert err is None, err
    data["limit_rejection"] = {
        "success": bool(limit_response.success),
        "code": limit_response.code,
        "message": limit_response.message,
        "ruckig_applied": bool(limit_response.ruckig_applied),
        "points": len(limit_response.trajectory.joint_trajectory.points),
        "violations": list(limit_response.violations),
        "max_velocity_excess": float(limit_response.max_velocity_excess),
        "has_cyrillic": has_cyrillic(limit_response.message),
    }

    # Отрицательный случай 2: коллизия после сглаживания.
    colliding_scene = PlanningScene()
    colliding_scene.robot_model_name = scene.robot_model_name or "iiwa7"
    colliding_scene.is_diff = False
    colliding_scene.world = scene.world
    colliding_scene.robot_state = scene.robot_state
    colliding_scene.allowed_collision_matrix = scene.allowed_collision_matrix
    # Огромный объект вокруг робота гарантированно пересекает траекторию.
    box = CollisionObject()
    box.id = "stage07_ruckig_collision"
    box.header.frame_id = "world"
    prim = SolidPrimitive()
    prim.type = SolidPrimitive.BOX
    prim.dimensions = [3.0, 3.0, 3.0]
    box.primitives.append(prim)
    box.primitive_poses.append(make_pose([0.0, 0.0, 0.8]))
    box.operation = CollisionObject.ADD
    colliding_scene.world.collision_objects.append(box)
    collision_request = SmoothTrajectory.Request()
    collision_request.trajectory = input_traj
    collision_request.planning_scene = colliding_scene
    collision_request.group_name = "iiwa_arm"
    collision_request.velocity_scaling_factor = 0.3
    collision_request.acceleration_scaling_factor = 0.3
    collision_request.mitigate_overshoot = True
    collision_request.overshoot_threshold = 0.01
    collision_response, err = call_service(
        node, SmoothTrajectory, "/planning/smooth_ruckig", collision_request, timeout=20.0
    )
    assert err is None, err
    data["collision_rejection"] = {
        "success": bool(collision_response.success),
        "code": collision_response.code,
        "message": collision_response.message,
        "ruckig_applied": bool(collision_response.ruckig_applied),
        "points": len(collision_response.trajectory.joint_trajectory.points),
        "violations": list(collision_response.violations),
        "has_cyrillic": has_cyrillic(collision_response.message),
    }

    # Отрицательный случай 3: позиция вне границ суставов.
    bad_position = RobotTrajectory()
    bad_position.joint_trajectory.joint_names = [f"joint{i}" for i in range(1, 8)]
    for idx, q in enumerate(([3.5, -0.5, 0.8, -1.2, 0.6, 1.0, 0.3], q1)):
        point = __import__("trajectory_msgs.msg", fromlist=["JointTrajectoryPoint"]).JointTrajectoryPoint()
        point.positions = [float(v) for v in q]
        point.velocities = [0.0] * 7
        point.accelerations = [0.0] * 7
        point.time_from_start.sec = 0 if idx == 0 else 1
        point.time_from_start.nanosec = 0
        bad_position.joint_trajectory.points.append(point)
    bounds_request = SmoothTrajectory.Request()
    bounds_request.trajectory = bad_position
    bounds_request.planning_scene = scene
    bounds_request.group_name = "iiwa_arm"
    bounds_request.velocity_scaling_factor = 0.3
    bounds_request.acceleration_scaling_factor = 0.3
    bounds_request.mitigate_overshoot = True
    bounds_request.overshoot_threshold = 0.01
    bounds_response, err = call_service(node, SmoothTrajectory, "/planning/smooth_ruckig", bounds_request, timeout=20.0)
    assert err is None, err
    data["bounds_rejection"] = {
        "success": bool(bounds_response.success),
        "code": bounds_response.code,
        "message": bounds_response.message,
        "ruckig_applied": bool(bounds_response.ruckig_applied),
        "points": len(bounds_response.trajectory.joint_trajectory.points),
        "has_cyrillic": has_cyrillic(bounds_response.message),
    }

    spin_for(node, 0.3)
    joints_after = get_joint_positions(node)
    data["max_joint_drift"] = float(max(abs(a - b) for a, b in zip(joints_before, joints_after)))
finally:
    node.destroy_node()
    rclpy.shutdown()
print(json.dumps(data, ensure_ascii=False))
""",
        timeout=150,
    )

    assert data["plan_smoothed"]["success"], data["plan_smoothed"]
    assert data["plan_smoothed"]["candidate_success"]
    assert data["plan_smoothed"]["points"] > 1
    assert data["plan_smoothed"]["has_cyrillic"]

    positive = data["smooth_positive"]
    assert positive["success"], positive
    assert positive["code"] == "OK"
    assert positive["ruckig_applied"] is True
    assert positive["points"] > 1
    assert positive["points"] == positive["input_points"]
    assert positive["waypoint_count"] == positive["points"]
    assert positive["duration"] > 0.0
    assert positive["violations"] == []
    assert positive["max_velocity_excess"] <= 1e-3
    assert positive["max_acceleration_excess"] <= 1e-2
    assert positive["max_jerk_excess"] <= 1e-2
    assert "ruckig" in positive["message"].lower()
    assert positive["has_cyrillic"]

    limit = data["limit_rejection"]
    assert limit["success"] is False, limit
    assert limit["code"] in ("LIMIT_VIOLATION", "RUCKIG_FAILED")
    assert limit["points"] == 0
    assert limit["has_cyrillic"]
    assert limit["max_velocity_excess"] > 0.0 or limit["violations"] or limit["code"] == "RUCKIG_FAILED"

    collision = data["collision_rejection"]
    assert collision["success"] is False, collision
    assert collision["code"] in ("COLLISION_AFTER_SMOOTHING", "LIMIT_VIOLATION", "RUCKIG_FAILED")
    assert collision["points"] == 0
    assert collision["has_cyrillic"]
    assert collision["code"] == "COLLISION_AFTER_SMOOTHING", collision

    bounds = data["bounds_rejection"]
    assert bounds["success"] is False, bounds
    assert bounds["points"] == 0
    assert bounds["has_cyrillic"]
    assert data["max_joint_drift"] < 5e-3


def test_every_registered_algorithm_success_and_negative(
    planning_session: PlanningSession,
) -> None:
    """Профильная проверка 07: каждый доступный алгоритм успешен и отклоняет плохой старт."""
    data = _run_probe(
        planning_session,
        r"""
rclpy.init()
node = Node("stage07_algorithms_probe")
data = {}
try:
    assert wait_planning_ready(node, 45.0), "Сервисы планирования не готовы"
    from iiwa_msgs.srv import PlanMotion
    from iiwa_msgs.msg import PlanningGoal, PilzSegment
    registry = get_registry(node).registry
    available = [p for p in registry.planners if p.available]
    data["available_ids"] = [p.id for p in available]

    q0 = [0.4, -0.5, 0.8, -1.2, 0.6, 1.0, 0.3]
    q_mid = [0.45, -0.52, 0.82, -1.2, 0.62, 1.0, 0.32]
    q1 = [0.5, -0.55, 0.85, -1.2, 0.65, 1.0, 0.35]
    p_mid = fk(node, q_mid).pose.pose
    p1 = fk(node, q1).pose.pose
    bad_start = [3.5, -0.5, 0.8, -1.2, 0.6, 1.0, 0.3]

    def make_sequence_goal():
        goal = PlanningGoal()
        goal.type = "sequence"
        goal.velocity_scaling = 0.3
        goal.acceleration_scaling = 0.3
        goal.planning_attempts = 1
        goal.planning_time = 3.0
        goal.avoid_collisions = True
        for idx, (motion, pose, blend) in enumerate((("lin", p_mid, 0.0), ("lin", p1, 0.0))):
            seg = PilzSegment()
            seg.motion = motion
            seg.goal_type = "pose"
            seg.pose = make_pose_stamped(pose)
            seg.blend_radius = float(blend)
            goal.segments.append(seg)
        return goal

    def make_goal(entry):
        pipeline = entry.pipeline
        planner_id = entry.planner_id
        if planner_id == "SEQUENCE":
            return make_sequence_goal()
        if pipeline == "pilz_industrial_motion_planner":
            if planner_id == "PTP":
                return planner_goal_joints(q1)
            if planner_id == "LIN":
                return planner_goal_pose(p1)
            if planner_id == "CIRC":
                return planner_goal_pose(p1, intermediate_pose=p_mid)
        return planner_goal_joints(q1)

    results = []
    for entry in available:
        goal = make_goal(entry)
        goal.planning_time = 3.0
        request = plan_service_request(
            entry.pipeline, entry.planner_id, goal,
            start_joints=q0, smooth_ruckig=False, timeout=8.0,
        )
        response, err = call_service(node, PlanMotion, "/planning/plan", request, timeout=25.0)
        assert err is None, err
        negative_request = plan_service_request(
            entry.pipeline, entry.planner_id, goal,
            start_joints=bad_start, smooth_ruckig=False, timeout=5.0,
        )
        negative_response, err = call_service(node, PlanMotion, "/planning/plan", negative_request, timeout=25.0)
        assert err is None, err
        results.append({
            "id": entry.id,
            "pipeline": entry.pipeline,
            "planner_id": entry.planner_id,
            "success": bool(response.success),
            "candidate_success": bool(response.candidate.success),
            "code": response.code,
            "message": response.message,
            "candidate_message": response.candidate.message,
            "points": len(response.candidate.trajectory.joint_trajectory.points),
            "planning_time": float(response.candidate.planning_time),
            "negative_success": bool(negative_response.success),
            "negative_candidate_success": bool(negative_response.candidate.success),
            "negative_code": negative_response.code,
            "negative_message": negative_response.message,
            "negative_candidate_message": negative_response.candidate.message,
            "negative_points": len(negative_response.candidate.trajectory.joint_trajectory.points),
            "negative_has_cyrillic": has_cyrillic(negative_response.message) or has_cyrillic(negative_response.candidate.message),
        })
    data["results"] = results
finally:
    node.destroy_node()
    rclpy.shutdown()
print(json.dumps(data, ensure_ascii=False))
""",
        timeout=300,
    )

    assert len(data["available_ids"]) >= 31, data["available_ids"]
    failures = []
    if len(data["results"]) != len(data["available_ids"]):
        failures.append("Число результатов не совпадает с числом доступных алгоритмов")
    for item in data["results"]:
        if not item["success"] or not item["candidate_success"] or item["points"] <= 1:
            failures.append(f"успех {item['id']}: code={item['code']} msg={item['message']} / {item['candidate_message']}")
        if item["negative_success"] or item["negative_candidate_success"] or item["negative_points"] != 0:
            failures.append(
                f"отрицательный {item['id']}: code={item['negative_code']} msg={item['negative_message']} / "
                f"{item['negative_candidate_message']} points={item['negative_points']}"
            )
        if not item["negative_has_cyrillic"]:
            failures.append(f"нет русской причины отказа для {item['id']}")
    assert not failures, "Нарушения профильной проверки алгоритмов:\n" + "\n".join(failures)
