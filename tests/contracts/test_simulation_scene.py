"""Контрактные тесты этапа 05: управление миром и препятствиями.

Проверяются четыре сценария спецификации simulation-scene на реальном
Gazebo Harmonic и MoveIt Planning Scene:
- «Управление временем»: пауза, одиночный шаг ровно на один физический такт,
  продолжение, положительный коэффициент скорости и отказ в физическом режиме.
- «Препятствия»: создание, перемещение и удаление SDF-объекта согласуются
  с Gazebo и Planning Scene; перемещение на путь TCP меняет ревизию, старый
  токен/план недействителен, пересекающий путь отклоняется по коллизии.
- «Согласованность»: потеря моста и сброс мира дают stale/consistent=false
  до полного снимка; восстановление меняет revision, сброс меняет epoch;
  старые токены и прежние задачи не возобновляются.
- «Захват»: attach/detach даёт объект ровно один раз — сначала относительно
  инструмента, затем в мире; Gazebo и Planning Scene согласованы.

Дополнительно проверяются статический стол и отсутствие дублей звеньев
робота в Planning Scene, установка пакета в чистый префикс, повторный
запуск/остановка без сиротских процессов.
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
BASE_XYZ = (0.25, 0.0, 0.79)
ROBOT_LINK_IDS = {
    "iiwa7",
    "world",
    "base_link",
    "link1",
    "link2",
    "link3",
    "link4",
    "link5",
    "link6",
    "link7",
    "link_ee",
    "patron",
    "tcp",
    "camera_holder",
    "camera_corner",
    "camera_hand",
    "camera_optical_frame",
}
STATIC_TABLE_ID = "collaborative_robot_table"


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


def _colcon_build(
    root: Path,
    packages: list[str],
    *,
    timeout: int = 420,
) -> InstalledWorkspace:
    """Собирает выбранные пакеты colcon в отдельный префикс."""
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
    root = tmp_path_factory.mktemp("simulation_scene_ws")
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
        workspace_install
        / "iiwa_description"
        / "share"
        / "iiwa_description"
        / "gazebo"
        / "worlds"
        / "workspace.sdf",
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


def _installed_setting(ws: InstalledWorkspace) -> Path:
    path = ws.install / "iiwa_config" / "share" / "iiwa_config" / "config" / "setting.yaml"
    assert path.is_file(), f"В установленном share нет профиля настроек: {path}"
    return path


def _write_setting(ws: InstalledWorkspace, target: Path) -> Path:
    """Создаёт тестовый корневой файл настроек без сервисов Foxglove и web."""
    data = yaml.safe_load(_installed_setting(ws).read_text(encoding="utf-8"))
    data.pop("profile", None)
    data["foxglove"]["enabled"] = False
    data["web"]["enabled"] = False
    data["digital_twin"]["gazebo"]["cameras"] = []
    target.write_text(yaml.safe_dump(data, allow_unicode=True), encoding="utf-8")
    return target


def _session_env(ws: InstalledWorkspace) -> tuple[dict[str, str], str, str]:
    """Окружение изолированной сессии: уникальные ROS_DOMAIN_ID и GZ_PARTITION."""
    suffix = uuid.uuid4().hex[:10]
    domain = str(120 + (uuid.uuid4().int % 80))
    partition = f"iiwa7_stage05_{suffix}"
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
    timeout: int = 90,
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
            f"stdout:\n{result.stdout}\nstderr:\n{result.stderr}"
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


def _find_process(partition: str, *fragments: str) -> int:
    """Находит процесс сессии, в командной строке которого есть все фрагменты."""
    for pid in _marker_pids(partition):
        try:
            cmdline = (
                Path(f"/proc/{pid}/cmdline")
                .read_bytes()
                .replace(b"\x00", b" ")
                .decode("utf-8", errors="replace")
            )
        except (FileNotFoundError, ProcessLookupError, PermissionError, OSError):
            continue
        if all(fragment in cmdline for fragment in fragments):
            return pid
    raise AssertionError(
        f"В сессии {partition} не найден процесс с фрагментами {fragments}; "
        f"PID: {_marker_pids(partition)}"
    )


class LaunchSession:
    """Запущенный `ros2 launch` симуляции в собственной группе процессов."""

    def __init__(
        self,
        ws: InstalledWorkspace,
        setting: Path,
        timeout: float,
        log_path: Path,
    ) -> None:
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


@pytest.fixture(scope="module")
def simulation_session(
    installed_workspace: InstalledWorkspace,
    tmp_path_factory: pytest.TempPathFactory,
):
    """Одна готовая изолированная симуляция Gazebo для сценариев этапа 05."""
    tmp = tmp_path_factory.mktemp("simulation_scene_session")
    setting = _write_setting(installed_workspace, tmp / "setting.yaml")
    session = LaunchSession(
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


# ---------------------------------------------------------------------------
# Общий код ROS-проб
# ---------------------------------------------------------------------------

PROBE_PRELUDE = r"""
import json
import math
import os
import subprocess
import time

import rclpy
from rclpy.node import Node

CYRILLIC = __import__("re").compile(r"[А-Яа-яЁё]")
BASE_XYZ = (0.25, 0.0, 0.79)
BASE_QUAT = (0.0, 0.0, 1.0, 0.0)  # yaw π
ROBOT_LINK_IDS = {
    "iiwa7", "world", "base_link", "link1", "link2", "link3", "link4",
    "link5", "link6", "link7", "link_ee", "patron", "tcp", "camera_holder",
    "camera_corner", "camera_hand", "camera_optical_frame",
}


def spin_for(node, seconds):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)


def wait_service(node, client, timeout=10.0):
    deadline = time.monotonic() + timeout
    while not client.service_is_ready() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    return client.service_is_ready()


def call_service(node, client, request, timeout=8.0):
    if not wait_service(node, client, timeout=min(timeout, 6.0)):
        return None, "SERVICE_UNAVAILABLE"
    future = client.call_async(request)
    deadline = time.monotonic() + timeout
    while not future.done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
    if not future.done():
        try:
            future.cancel()
        except Exception:
            pass
        return None, "SERVICE_TIMEOUT"
    try:
        return future.result(), None
    except Exception as exc:
        return None, f"SERVICE_ERROR:{exc}"


def get_status(node, client, timeout=8.0):
    from iiwa_msgs.srv import GetSimulationStatus
    response, err = call_service(node, client, GetSimulationStatus.Request(), timeout)
    if err:
        return None, err
    return response, None


def wait_status(node, client, predicate, timeout=12.0):
    deadline = time.monotonic() + timeout
    last = None
    while time.monotonic() < deadline:
        response, err = get_status(node, client, timeout=3.0)
        if err:
            last = {"error": err}
        else:
            last = {
                "consistent": bool(response.status.consistent),
                "stale": bool(response.status.stale),
                "bridge_state": response.status.bridge_state,
                "revision": int(response.status.revision),
                "epoch": int(response.status.epoch),
                "paused": bool(response.status.paused),
                "code": response.status.code,
                "message": response.status.message,
                "in_simulation": bool(response.status.in_simulation),
                "mode": response.status.mode,
                "speed_factor": float(response.status.speed_factor),
                "sim_time": float(response.status.sim_time),
                "object_count": int(response.status.object_count),
            }
            if predicate(response):
                return response, last
        spin_for(node, 0.15)
    return None, last


def round_vec(values):
    return [round(float(v), 6) for v in values]


def pose_from_transform(transform):
    trans = transform.transform.translation
    rot = transform.transform.rotation
    return [trans.x, trans.y, trans.z, rot.x, rot.y, rot.z, rot.w]


def lookup_tcp(node, timeout=12.0):
    from tf2_ros import Buffer, TransformListener
    buffer = getattr(node, "_stage05_tf_buffer", None)
    if buffer is None:
        buffer = Buffer()
        listener = TransformListener(buffer, node)
        node._stage05_tf_buffer = buffer
        node._stage05_tf_listener = listener
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        try:
            tr = buffer.lookup_transform("base_link", "tcp", rclpy.time.Time())
            return tr
        except Exception:
            pass
    raise RuntimeError("TF base_link -> tcp не получен")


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


def planning_to_gazebo(pose):
    # База робота в Gazebo смещена в (+0.25, 0, 0.79) и повёрнута на yaw π.
    return pose_compose([*BASE_XYZ, *BASE_QUAT], pose)


def quat_angle(a, b):
    dot = abs(sum(x * y for x, y in zip(a, b)))
    dot = max(-1.0, min(1.0, dot))
    return 2.0 * math.acos(dot)


def pose_close(actual, expected, pos_tol=3e-3, ang_tol=2e-2):
    dpos = math.sqrt(sum((actual[i] - expected[i]) ** 2 for i in range(3)))
    angular = quat_angle(actual[3:7], expected[3:7])
    return dpos <= pos_tol and angular <= ang_tol


def read_gazebo_pose(world_name, entity_name):
    result = subprocess.run(
        [
            "gz", "topic", "-e",
            "-t", f"/world/{world_name}/pose/info",
            "--json-output", "-n", "1",
        ],
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=8,
        env=os.environ,
    )
    if result.returncode != 0:
        raise RuntimeError(f"pose/info недоступен: {result.stderr}")
    lines = [line for line in result.stdout.splitlines() if line.lstrip().startswith("{")]
    if not lines:
        raise RuntimeError(f"pose/info не вернул JSON: {result.stdout}")
    data = json.loads(lines[-1])
    matches = []
    for item in data.get("pose", []):
        if item.get("name") != entity_name:
            continue
        pos = item.get("position") or {}
        ori = item.get("orientation") or {}
        matches.append({
            "id": int(item.get("id", 0)),
            "name": item.get("name", ""),
            "pose": [
                float(pos.get("x", 0.0)),
                float(pos.get("y", 0.0)),
                float(pos.get("z", 0.0)),
                float(ori.get("x", 0.0)),
                float(ori.get("y", 0.0)),
                float(ori.get("z", 0.0)),
                float(ori.get("w", 1.0)),
            ],
        })
    return matches


def get_planning_scene(node, client):
    from moveit_msgs.srv import GetPlanningScene
    request = GetPlanningScene.Request()
    request.components.components = 4 | 8 | 16
    response, err = call_service(node, client, request, timeout=10.0)
    if err:
        return None, err
    return response.scene, None


def collision_object_ids(scene):
    return [obj.id for obj in scene.world.collision_objects]


def attached_object_ids(scene):
    return [item.object.id for item in scene.robot_state.attached_collision_objects]


def object_pose(obj):
    pos = obj.pose.position
    ori = obj.pose.orientation
    return [pos.x, pos.y, pos.z, ori.x, ori.y, ori.z, ori.w]
"""


# ---------------------------------------------------------------------------
# 1. Управление временем
# ---------------------------------------------------------------------------

TIME_CONTROL_PROBE = PROBE_PRELUDE + r"""
from rosgraph_msgs.msg import Clock
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

try:
    from iiwa_msgs.srv import ControlSimulation, GetSimulationStatus
except Exception as exc:
    print(json.dumps({"error": f"Отсутствует контрактный тип iiwa_msgs: {exc}"}, ensure_ascii=False))
    raise SystemExit(0)

rclpy.init()
node = Node("stage05_time_probe")
data = {"error": None}
try:
    clock_values = []
    qos_clock = QoSProfile(
        depth=10,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )
    node.create_subscription(
        Clock,
        "/clock",
        lambda msg: clock_values.append(msg.clock.sec + msg.clock.nanosec * 1e-9),
        qos_clock,
    )
    status_client = node.create_client(GetSimulationStatus, "/simulation/status")
    control_client = node.create_client(ControlSimulation, "/simulation/control")

    if not wait_service(node, status_client, 6.0) or not wait_service(node, control_client, 6.0):
        data["error"] = "Сервисы /simulation/status или /simulation/control недоступны"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)

    status, last = wait_status(
        node,
        status_client,
        lambda resp: resp.success and resp.status.consistent and not resp.status.stale,
        timeout=15.0,
    )
    if status is None:
        data["error"] = f"Сцена не стала согласованной: {last}"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    data["initial"] = last
    data["in_simulation"] = bool(status.status.in_simulation)

    def call_control(operation, speed_factor=0.0, steps=0):
        request = ControlSimulation.Request()
        request.operation = operation
        request.speed_factor = float(speed_factor)
        request.steps = int(steps)
        response, err = call_service(node, control_client, request, timeout=10.0)
        if err:
            raise RuntimeError(f"Операция {operation}: {err}")
        return response

    spin_for(node, 0.5)
    clock_values.clear()
    spin_for(node, 0.4)
    clock_deadline = time.monotonic() + 3.0
    while not clock_values and time.monotonic() < clock_deadline:
        spin_for(node, 0.1)
    if not clock_values:
        data["error"] = "Сообщения /clock не поступают до паузы"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    paused_before = max(clock_values)

    paused_resp = call_control("pause")
    data["pause_ok"] = bool(paused_resp.success)
    data["pause_code"] = paused_resp.code
    data["pause_message"] = paused_resp.message
    data["paused_status"] = bool(paused_resp.status.paused)
    # Даём паузе примениться и берём опорное значение уже после неё; при
    # отсутствии новых сообщений сохраняется ранее полученное paused_before.
    spin_for(node, 0.3)
    spin_for(node, 0.4)
    paused_reference = max(clock_values) if clock_values else paused_before
    clock_values.clear()
    spin_for(node, 0.5)
    # На паузе Gazebo может вообще не публиковать новые /clock: отсутствие
    # сообщений — нулевой сдвиг относительно опорного значения. Если же
    # сообщения есть, сравнение с опорным ловит даже одиночный скачок.
    pause_values = [paused_reference] + list(clock_values)
    paused_span = max(pause_values) - min(pause_values)
    data["paused_span"] = paused_span
    paused_time = max(pause_values)

    clock_values.clear()
    step_resp = call_control("step", steps=1)
    data["step_ok"] = bool(step_resp.success)
    data["step_code"] = step_resp.code
    data["step_paused_after"] = bool(step_resp.status.paused)
    spin_for(node, 0.4)
    step_values = [paused_time] + list(clock_values)
    stepped_time = max(step_values)
    step_advance = stepped_time - paused_time
    data["step_advance"] = step_advance
    spin_for(node, 0.3)
    clock_values.clear()
    spin_for(node, 0.4)
    # После шага опорным является реально достигнутое время шага; отсутствие
    # новых сообщений означает 0.0, а любое продвижение или откат — ненулевой span.
    after_step_values = [stepped_time] + list(clock_values)
    after_step_span = max(after_step_values) - min(after_step_values)
    data["after_step_span"] = after_step_span

    bad_speed = call_control("set_speed_factor", speed_factor=0.0)
    data["bad_speed_ok"] = bool(bad_speed.success)
    data["bad_speed_code"] = bad_speed.code
    data["bad_speed_message"] = bad_speed.message

    resume_resp = call_control("resume")
    data["resume_ok"] = bool(resume_resp.success)
    data["resume_paused"] = bool(resume_resp.status.paused)
    spin_for(node, 0.5)
    clock_values.clear()
    wall_start = time.monotonic()
    spin_for(node, 1.0)
    wall_elapsed = time.monotonic() - wall_start
    data["resume_span"] = (max(clock_values) - min(clock_values)) if clock_values else None
    baseline_rate = (
        (data["resume_span"] / max(wall_elapsed, 1e-6))
        if data["resume_span"] is not None
        else 0.0
    )
    data["baseline_rate"] = baseline_rate

    speed_resp = call_control("set_speed_factor", speed_factor=2.0)
    data["speed_ok"] = bool(speed_resp.success)
    data["speed_code"] = speed_resp.code
    data["speed_status_factor"] = float(speed_resp.status.speed_factor)
    slow_resp = call_control("set_speed_factor", speed_factor=0.05)
    data["slow_ok"] = bool(slow_resp.success)
    data["slow_code"] = slow_resp.code
    data["slow_status_factor"] = float(slow_resp.status.speed_factor)
    spin_for(node, 0.5)
    clock_values.clear()
    wall_start = time.monotonic()
    spin_for(node, 1.0)
    wall_elapsed = time.monotonic() - wall_start
    if len(clock_values) >= 2:
        sim_elapsed = clock_values[-1] - clock_values[0]
        rate = sim_elapsed / max(wall_elapsed, 1e-6)
    else:
        sim_elapsed = 0.0
        rate = 0.0
    data["speed_clock_rate"] = rate
    data["speed_wall_elapsed"] = wall_elapsed
    data["speed_sim_elapsed"] = sim_elapsed
    data["speed_ratio"] = (rate / baseline_rate) if baseline_rate > 1e-6 else 0.0

    restore = call_control("set_speed_factor", speed_factor=1.0)
    data["restore_ok"] = bool(restore.success)
    data["restore_code"] = restore.code
    data["restore_message"] = restore.message
    spin_for(node, 0.2)
    final_status, final_last = wait_status(
        node,
        status_client,
        lambda resp: resp.success,
        timeout=3.0,
    )
    data["final_status"] = final_last
finally:
    node.destroy_node()
    rclpy.shutdown()

print(json.dumps(data, ensure_ascii=False))
"""


def test_time_control_pause_step_resume_and_speed(
    installed_workspace: InstalledWorkspace,
    simulation_session: LaunchSession,
) -> None:
    """«Управление временем»: пауза, шаг ровно на такт, скорость и статус."""
    data = _run_ros_python(installed_workspace, simulation_session.env, TIME_CONTROL_PROBE, timeout=90)
    assert data.get("error") is None, data.get("error")
    assert data["in_simulation"] is True
    assert data["pause_ok"] and data["pause_code"] == "OK", data
    assert CYRILLIC.search(data["pause_message"]), data["pause_message"]
    assert data["paused_status"] is True
    assert data["paused_span"] is not None and data["paused_span"] <= 1e-4, (
        f"На паузе /clock продолжал идти: {data['paused_span']}"
    )
    assert data["step_ok"] and data["step_code"] == "OK", data
    assert data["step_paused_after"] is True, "После шага симуляция должна остаться на паузе"
    advance = data["step_advance"]
    assert advance is not None and 0.0005 <= advance <= 0.005, (
        f"Шаг должен сдвинуть время на один физический такт 0.001 с: {advance}"
    )
    assert data["after_step_span"] is not None and data["after_step_span"] <= 1e-4, (
        f"После шага время должно снова стоять: {data['after_step_span']}"
    )
    assert data["bad_speed_ok"] is False and data["bad_speed_code"] == "INVALID_SPEED_FACTOR", data
    assert CYRILLIC.search(data["bad_speed_message"]), data["bad_speed_message"]
    assert data["resume_ok"] is True and data["resume_paused"] is False, data
    assert data["resume_span"] is not None and data["resume_span"] > 0.02, data
    assert data["baseline_rate"] > 1e-4, data
    assert data["speed_ok"] is True and data["speed_code"] == "OK", data
    assert abs(data["speed_status_factor"] - 2.0) <= 1e-6, data
    assert data["slow_ok"] is True and data["slow_code"] == "OK", data
    assert abs(data["slow_status_factor"] - 0.05) <= 1e-9, data
    assert data["speed_ratio"] < 0.7, (
        f"Коэффициент скорости 0.05 не замедлил Gazebo: {data['speed_ratio']}"
    )
    assert data["restore_ok"] is True, {
        "restore_code": data.get("restore_code"),
        "restore_message": data.get("restore_message"),
    }


# ---------------------------------------------------------------------------
# 2. Препятствия
# ---------------------------------------------------------------------------

OBSTACLES_PROBE = PROBE_PRELUDE + r"""
from geometry_msgs.msg import Pose, Point, Quaternion, Vector3

try:
    from iiwa_msgs.srv import (
        CheckCollision,
        CreateSceneObject,
        DeleteSceneObject,
        GetSimulationStatus,
        UpdateSceneObject,
        ValidatePlan,
    )
    from moveit_msgs.srv import GetPlanningScene
except Exception as exc:
    print(json.dumps({"error": f"Отсутствует контрактный тип: {exc}"}, ensure_ascii=False))
    raise SystemExit(0)

rclpy.init()
node = Node("stage05_obstacles_probe")
data = {"error": None}
WORLD_NAME = "workspace"
try:
    status_client = node.create_client(GetSimulationStatus, "/simulation/status")
    create_client = node.create_client(CreateSceneObject, "/scene/create_object")
    update_client = node.create_client(UpdateSceneObject, "/scene/update_object")
    delete_client = node.create_client(DeleteSceneObject, "/scene/delete_object")
    check_client = node.create_client(CheckCollision, "/scene/check_collision")
    validate_client = node.create_client(ValidatePlan, "/scene/validate_plan")
    scene_client = node.create_client(GetPlanningScene, "/get_planning_scene")

    required = [status_client, create_client, update_client, delete_client, check_client, validate_client]
    if not all(wait_service(node, client, 8.0) for client in required):
        data["error"] = "Сервисы сцены /simulation/status или /scene/* недоступны"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)

    status, last = wait_status(
        node,
        status_client,
        lambda resp: resp.success and resp.status.consistent and not resp.status.stale,
        timeout=15.0,
    )
    if status is None:
        data["error"] = f"Сцена не согласована: {last}"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    epoch = int(status.status.epoch)
    initial_revision = int(status.status.revision)

    tcp_tr = lookup_tcp(node)
    tcp = pose_from_transform(tcp_tr)
    x, y, z = tcp[0], tcp[1], tcp[2]
    data["tcp"] = round_vec(tcp)
    path_start = [x - 0.10, y, z, 0.0, 0.0, 0.0, 1.0]
    path_end = [x + 0.10, y, z, 0.0, 0.0, 0.0, 1.0]
    away = [x, y + 0.35, z, 0.0, 0.0, 0.0, 1.0]

    def make_pose(values):
        pose = Pose()
        pose.position = Point(x=values[0], y=values[1], z=values[2])
        pose.orientation = Quaternion(x=values[3], y=values[4], z=values[5], w=values[6])
        return pose

    def check_path(revision, epoch_value, poses):
        request = CheckCollision.Request()
        request.expected_revision = int(revision)
        request.expected_epoch = int(epoch_value)
        request.radius = 0.03
        request.poses = [make_pose(p) for p in poses]
        response, err = call_service(node, check_client, request, timeout=10.0)
        if err:
            raise RuntimeError(f"CheckCollision: {err}")
        return response

    free_before = check_path(initial_revision, epoch, [path_start, path_end])
    data["free_before"] = {
        "valid": bool(free_before.valid),
        "collided": bool(free_before.collided),
        "code": free_before.code,
        "message": free_before.message,
    }

    create_request = CreateSceneObject.Request()
    create_request.object.id = "test_box"
    create_request.object.shape = "box"
    create_request.object.dimensions = Vector3(x=0.12, y=0.12, z=0.12)
    create_request.object.pose = make_pose(away)
    create_request.object.is_static = True
    create_req = create_request
    create_resp, err = call_service(node, create_client, create_req, timeout=12.0)
    if err:
        data["error"] = f"CreateSceneObject: {err}"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    data["create"] = {
        "success": bool(create_resp.success),
        "code": create_resp.code,
        "message": create_resp.message,
        "revision": int(create_resp.revision),
        "epoch": int(create_resp.epoch),
        "gazebo_name": create_resp.object.gazebo_name,
        "gazebo_entity_id": int(create_resp.object.gazebo_entity_id),
        "pose": round_vec(object_pose(create_resp.object)),
    }
    if not create_resp.success:
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    rev1 = int(create_resp.revision)
    gz_matches = read_gazebo_pose(WORLD_NAME, create_resp.object.gazebo_name)
    data["gazebo_after_create"] = gz_matches
    gz_pose_after_create = gz_matches[0]["pose"] if len(gz_matches) == 1 else None
    data["gazebo_pose_close_create"] = bool(
        gz_pose_after_create and pose_close(gz_pose_after_create, planning_to_gazebo(away))
    )

    scene, err = get_planning_scene(node, scene_client)
    if err:
        data["error"] = f"GetPlanningScene: {err}"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    world_ids = collision_object_ids(scene)
    created_objs = [obj for obj in scene.world.collision_objects if obj.id == "test_box"]
    data["planning_after_create"] = {
        "ids": world_ids,
        "test_box_count": len(created_objs),
        "table_count": world_ids.count("collaborative_robot_table"),
        "robot_duplicates": sorted(set(world_ids) & ROBOT_LINK_IDS),
        "attached": attached_object_ids(scene),
        "pose": round_vec(object_pose(created_objs[0])) if created_objs else None,
        "box_dims": round_vec(created_objs[0].primitives[0].dimensions) if created_objs else [],
    }

    validate_request = ValidatePlan.Request()
    validate_request.revision = rev1
    validate_request.epoch = epoch
    validate_old, err = call_service(node, validate_client, validate_request, timeout=6.0)
    if err:
        raise RuntimeError(f"ValidatePlan: {err}")
    data["validate_created"] = {"valid": bool(validate_old.valid), "code": validate_old.code}

    update_request = UpdateSceneObject.Request()
    update_request.object.id = "test_box"
    update_request.object.shape = "box"
    update_request.object.dimensions = Vector3(x=0.12, y=0.12, z=0.12)
    update_request.object.pose = make_pose([x, y, z, 0.0, 0.0, 0.0, 1.0])
    update_request.object.is_static = True
    update_resp, err = call_service(node, update_client, update_request, timeout=12.0)
    if err:
        data["error"] = f"UpdateSceneObject: {err}"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    data["update"] = {
        "success": bool(update_resp.success),
        "code": update_resp.code,
        "message": update_resp.message,
        "revision": int(update_resp.revision),
        "gazebo_name": update_resp.object.gazebo_name,
        "gazebo_entity_id": int(update_resp.object.gazebo_entity_id),
        "pose": round_vec(object_pose(update_resp.object)),
    }
    if not update_resp.success:
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    rev2 = int(update_resp.revision)
    gz_matches = read_gazebo_pose(WORLD_NAME, update_resp.object.gazebo_name)
    data["gazebo_after_update"] = gz_matches
    gz_pose_after_update = gz_matches[0]["pose"] if len(gz_matches) == 1 else None
    data["gazebo_pose_close_update"] = bool(
        gz_pose_after_update and pose_close(gz_pose_after_update, planning_to_gazebo([x, y, z, 0, 0, 0, 1]))
    )

    scene, err = get_planning_scene(node, scene_client)
    if err:
        raise RuntimeError(f"GetPlanningScene после update: {err}")
    updated_objs = [obj for obj in scene.world.collision_objects if obj.id == "test_box"]
    data["planning_after_update"] = {
        "count": len(updated_objs),
        "pose": round_vec(object_pose(updated_objs[0])) if updated_objs else None,
        "pose_close": bool(
            updated_objs
            and pose_close(object_pose(updated_objs[0]), [x, y, z, 0, 0, 0, 1])
        ),
    }

    validate_stale, err = call_service(node, validate_client, validate_request, timeout=6.0)
    if err:
        raise RuntimeError(f"ValidatePlan stale: {err}")
    data["validate_old_token"] = {
        "valid": bool(validate_stale.valid),
        "code": validate_stale.code,
        "message": validate_stale.message,
        "revision": int(validate_stale.revision),
    }
    check_old = check_path(rev1, epoch, [path_start, path_end])
    data["check_old_token"] = {
        "valid": bool(check_old.valid),
        "collided": bool(check_old.collided),
        "code": check_old.code,
        "message": check_old.message,
    }
    check_blocked = check_path(rev2, epoch, [path_start, path_end])
    data["check_blocked"] = {
        "valid": bool(check_blocked.valid),
        "collided": bool(check_blocked.collided),
        "code": check_blocked.code,
        "message": check_blocked.message,
        "collision_object_id": check_blocked.collision_object_id,
    }

    delete_request = DeleteSceneObject.Request()
    delete_request.id = "test_box"
    delete_resp, err = call_service(node, delete_client, delete_request, timeout=12.0)
    if err:
        data["error"] = f"DeleteSceneObject: {err}"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    data["delete"] = {
        "success": bool(delete_resp.success),
        "code": delete_resp.code,
        "message": delete_resp.message,
        "revision": int(delete_resp.revision),
    }
    if not delete_resp.success:
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    rev3 = int(delete_resp.revision)
    data["gazebo_after_delete"] = read_gazebo_pose(WORLD_NAME, create_resp.object.gazebo_name)
    scene, err = get_planning_scene(node, scene_client)
    if err:
        raise RuntimeError(f"GetPlanningScene после delete: {err}")
    data["planning_after_delete"] = {
        "ids": collision_object_ids(scene),
        "test_box_count": collision_object_ids(scene).count("test_box"),
        "table_count": collision_object_ids(scene).count("collaborative_robot_table"),
    }
    check_free = check_path(rev3, epoch, [path_start, path_end])
    data["check_after_delete"] = {
        "valid": bool(check_free.valid),
        "collided": bool(check_free.collided),
        "code": check_free.code,
        "message": check_free.message,
    }
finally:
    node.destroy_node()
    rclpy.shutdown()

print(json.dumps(data, ensure_ascii=False))
"""


def test_scene_obstacles_gazebo_moveit_and_collision(
    installed_workspace: InstalledWorkspace,
    simulation_session: LaunchSession,
) -> None:
    """«Препятствия»: create/update/delete, ревизия, коллизия и снятие блокировки."""
    data = _run_ros_python(installed_workspace, simulation_session.env, OBSTACLES_PROBE, timeout=120)
    assert data.get("error") is None, data.get("error")
    assert data["free_before"]["valid"] is True and data["free_before"]["code"] == "OK", data["free_before"]

    create = data["create"]
    assert create["success"] is True and create["code"] == "OK", create
    assert CYRILLIC.search(create["message"]), create["message"]
    assert create["revision"] > 0 and create["epoch"] > 0, create
    assert create["gazebo_name"] and create["gazebo_entity_id"] > 0, create
    assert len(data["gazebo_after_create"]) == 1, (
        f"Объект в Gazebo должен присутствовать ровно один раз: {data['gazebo_after_create']}"
    )
    assert data["gazebo_after_create"][0]["id"] == create["gazebo_entity_id"], data
    assert data["gazebo_pose_close_create"] is True, data["gazebo_after_create"]

    planning = data["planning_after_create"]
    assert planning["test_box_count"] == 1, f"Объект в Planning Scene не создан ровно один раз: {planning}"
    assert planning["table_count"] == 1, f"Статический стол должен быть ровно один: {planning}"
    assert not planning["robot_duplicates"], f"Звенья робота дублированы в сцене: {planning['robot_duplicates']}"
    assert planning["attached"] == [], planning
    assert planning["pose"] is not None, planning
    assert planning["box_dims"] and all(abs(v - 0.12) <= 1e-6 for v in planning["box_dims"]), planning
    assert data["validate_created"] == {"valid": True, "code": "OK"}, data["validate_created"]

    update = data["update"]
    assert update["success"] is True and update["code"] == "OK", update
    assert update["revision"] > create["revision"], (create, update)
    assert len(data["gazebo_after_update"]) == 1, data["gazebo_after_update"]
    assert data["gazebo_after_update"][0]["id"] == create["gazebo_entity_id"], (
        f"Перемещение не должно создавать дубль сущности: {data['gazebo_after_update']}"
    )
    assert data["gazebo_pose_close_update"] is True, data["gazebo_after_update"]
    assert data["planning_after_update"]["count"] == 1, data["planning_after_update"]
    assert data["planning_after_update"]["pose_close"] is True, data["planning_after_update"]

    stale = data["validate_old_token"]
    assert stale["valid"] is False and stale["code"] == "STALE_SCENE_REVISION", stale
    assert CYRILLIC.search(stale["message"]), stale["message"]
    assert stale["revision"] >= update["revision"], stale
    old_check = data["check_old_token"]
    assert old_check["valid"] is False and old_check["collided"] is False, old_check
    assert old_check["code"] == "STALE_SCENE_REVISION", old_check

    blocked = data["check_blocked"]
    assert blocked["valid"] is False and blocked["collided"] is True, blocked
    assert blocked["code"] == "PATH_COLLISION", blocked
    assert blocked["collision_object_id"] == "test_box", blocked
    assert CYRILLIC.search(blocked["message"]), blocked["message"]

    delete = data["delete"]
    assert delete["success"] is True and delete["code"] == "OK", delete
    assert delete["revision"] > update["revision"], (update, delete)
    assert data["gazebo_after_delete"] == [], (
        f"После удаления объекта в Gazebo не должно остаться: {data['gazebo_after_delete']}"
    )
    after_del = data["planning_after_delete"]
    assert after_del["test_box_count"] == 0, after_del
    assert after_del["table_count"] == 1, after_del
    free_after = data["check_after_delete"]
    assert free_after["valid"] is True and free_after["collided"] is False, free_after
    assert free_after["code"] == "OK", free_after


# ---------------------------------------------------------------------------
# 3. Захват
# ---------------------------------------------------------------------------

ATTACH_PROBE = PROBE_PRELUDE + r"""
from geometry_msgs.msg import Pose, Point, Quaternion, Vector3

try:
    from iiwa_msgs.srv import (
        AttachObject,
        CreateSceneObject,
        DeleteSceneObject,
        DetachObject,
        GetSimulationStatus,
    )
    from moveit_msgs.srv import GetPlanningScene
except Exception as exc:
    print(json.dumps({"error": f"Отсутствует контрактный тип: {exc}"}, ensure_ascii=False))
    raise SystemExit(0)

rclpy.init()
node = Node("stage05_attach_probe")
data = {"error": None}
WORLD_NAME = "workspace"
try:
    status_client = node.create_client(GetSimulationStatus, "/simulation/status")
    create_client = node.create_client(CreateSceneObject, "/scene/create_object")
    delete_client = node.create_client(DeleteSceneObject, "/scene/delete_object")
    attach_client = node.create_client(AttachObject, "/scene/attach_object")
    detach_client = node.create_client(DetachObject, "/scene/detach_object")
    scene_client = node.create_client(GetPlanningScene, "/get_planning_scene")
    if not all(
        wait_service(node, client, 8.0)
        for client in (status_client, create_client, delete_client, attach_client, detach_client)
    ):
        data["error"] = "Сервисы /scene/attach_object, /scene/detach_object или сцены недоступны"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    status, last = wait_status(
        node,
        status_client,
        lambda resp: resp.success and resp.status.consistent and not resp.status.stale,
        timeout=15.0,
    )
    if status is None:
        data["error"] = f"Сцена не согласована: {last}"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    epoch = int(status.status.epoch)

    tcp_tr = lookup_tcp(node)
    tcp = pose_from_transform(tcp_tr)
    x, y, z = tcp[0], tcp[1], tcp[2]
    data["tcp"] = round_vec(tcp)
    initial_pose = [x - 0.15, y - 0.25, z, 0.0, 0.0, 0.0, 1.0]

    def make_pose(values):
        pose = Pose()
        pose.position = Point(x=values[0], y=values[1], z=values[2])
        pose.orientation = Quaternion(x=values[3], y=values[4], z=values[5], w=values[6])
        return pose

    create_req = CreateSceneObject.Request()
    create_req.object.id = "attach_box"
    create_req.object.shape = "box"
    create_req.object.dimensions = Vector3(x=0.10, y=0.10, z=0.10)
    create_req.object.pose = make_pose(initial_pose)
    create_req.object.is_static = True
    create_resp, err = call_service(node, create_client, create_req, timeout=12.0)
    if err or not create_resp.success:
        data["error"] = f"CreateSceneObject: err={err}, code={getattr(create_resp, 'code', '')}, msg={getattr(create_resp, 'message', '')}"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    gz_name = create_resp.object.gazebo_name
    entity_id = int(create_resp.object.gazebo_entity_id)
    rev1 = int(create_resp.revision)
    data["create"] = {"revision": rev1, "gazebo_name": gz_name, "entity_id": entity_id}

    attach_relative = [0.0, 0.0, 0.15, 0.0, 0.0, 0.0, 1.0]
    attach_req = AttachObject.Request()
    attach_req.id = "attach_box"
    attach_req.link_name = "tcp"
    attach_req.relative_pose = make_pose(attach_relative)
    attach_req.use_relative_pose = True
    attach_resp, err = call_service(node, attach_client, attach_req, timeout=12.0)
    if err:
        data["error"] = f"AttachObject: {err}"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    data["attach"] = {
        "success": bool(attach_resp.success),
        "code": attach_resp.code,
        "message": attach_resp.message,
        "revision": int(attach_resp.revision),
        "attached": bool(attach_resp.object.attached),
        "link_name": attach_resp.object.link_name,
        "gazebo_name": attach_resp.object.gazebo_name,
        "entity_id": int(attach_resp.object.gazebo_entity_id),
        "pose": round_vec(object_pose(attach_resp.object)),
    }
    if attach_resp.success:
        scene, scene_err = get_planning_scene(node, scene_client)
        if scene_err:
            raise RuntimeError(f"GetPlanningScene attach: {scene_err}")
        attached_items = [
            item for item in scene.robot_state.attached_collision_objects
            if item.object.id == "attach_box"
        ]
        data["planning_after_attach"] = {
            "attached_count": len(attached_items),
            "link_name": attached_items[0].link_name if attached_items else "",
            "world_count": collision_object_ids(scene).count("attach_box"),
            "world_ids": collision_object_ids(scene),
        }
        spin_for(node, 0.5)
        gz_after_attach = read_gazebo_pose(WORLD_NAME, gz_name)
        current_tcp = pose_from_transform(lookup_tcp(node))
        data["gazebo_after_attach"] = gz_after_attach
        data["current_tcp_after_attach"] = round_vec(current_tcp)
        expected_attached = pose_compose(current_tcp, attach_relative)
        data["gazebo_attach_close"] = bool(
            len(gz_after_attach) == 1
            and pose_close(
                gz_after_attach[0]["pose"],
                planning_to_gazebo(expected_attached),
                pos_tol=2e-2,
                ang_tol=1e-1,
            )
        )
        data["robot_stable_after_attach"] = pose_close(
            current_tcp, tcp, pos_tol=5e-2, ang_tol=1e-1
        )
        data["gazebo_attach_id_same"] = bool(
            len(gz_after_attach) == 1 and gz_after_attach[0]["id"] == entity_id
        )

        detach_req = DetachObject.Request()
        detach_req.id = "attach_box"
        detach_resp, err = call_service(node, detach_client, detach_req, timeout=12.0)
        if err:
            data["error"] = f"DetachObject: {err}"
            print(json.dumps(data, ensure_ascii=False))
            raise SystemExit(0)
        data["detach"] = {
            "success": bool(detach_resp.success),
            "code": detach_resp.code,
            "message": detach_resp.message,
            "revision": int(detach_resp.revision),
            "attached": bool(detach_resp.object.attached),
            "link_name": detach_resp.object.link_name,
            "gazebo_name": detach_resp.object.gazebo_name,
            "entity_id": int(detach_resp.object.gazebo_entity_id),
            "pose": round_vec(object_pose(detach_resp.object)),
        }
        if detach_resp.success:
            scene2, scene_err = get_planning_scene(node, scene_client)
            if scene_err:
                raise RuntimeError(f"GetPlanningScene detach: {scene_err}")
            attached_items2 = [
                item for item in scene2.robot_state.attached_collision_objects
                if item.object.id == "attach_box"
            ]
            world_items2 = [
                obj for obj in scene2.world.collision_objects
                if obj.id == "attach_box"
            ]
            gz_after_detach = read_gazebo_pose(WORLD_NAME, gz_name)
            data["planning_after_detach"] = {
                "attached_count": len(attached_items2),
                "world_count": len(world_items2),
                "world_pose": round_vec(object_pose(world_items2[0])) if world_items2 else None,
                "world_ids": collision_object_ids(scene2),
            }
            data["gazebo_after_detach"] = gz_after_detach
            data["gazebo_detach_close"] = bool(
                len(gz_after_detach) == 1
                and pose_close(
                    gz_after_detach[0]["pose"],
                    planning_to_gazebo(object_pose(detach_resp.object)),
                )
            )
            data["planning_detach_close"] = bool(
                world_items2
                and pose_close(
                    object_pose(world_items2[0]),
                    object_pose(detach_resp.object),
                )
            )
            data["gazebo_detach_id_same"] = bool(
                len(gz_after_detach) == 1 and gz_after_detach[0]["id"] == entity_id
            )
        delete_req = DeleteSceneObject.Request()
        delete_req.id = "attach_box"
        cleanup_resp, err = call_service(node, delete_client, delete_req, timeout=12.0)
        data["cleanup"] = {
            "success": bool(cleanup_resp.success) if cleanup_resp else False,
            "error": err,
        }
finally:
    node.destroy_node()
    rclpy.shutdown()

print(json.dumps(data, ensure_ascii=False))
"""


def test_attach_and_detach_single_presence(
    installed_workspace: InstalledWorkspace,
    simulation_session: LaunchSession,
) -> None:
    """«Захват»: attach/detach — объект ровно один раз и согласован с Gazebo."""
    data = _run_ros_python(installed_workspace, simulation_session.env, ATTACH_PROBE, timeout=120)
    assert data.get("error") is None, data.get("error")
    assert data.get("attach", {}).get("success") is True, data.get("attach", data)
    attach = data["attach"]
    assert attach["code"] == "OK", attach
    assert CYRILLIC.search(attach["message"]), attach["message"]
    assert attach["attached"] is True and attach["link_name"] == "tcp", attach
    assert attach["revision"] > data["create"]["revision"], data
    assert attach["entity_id"] == data["create"]["entity_id"], attach

    after_attach = data["planning_after_attach"]
    assert after_attach["attached_count"] == 1, (
        f"Прикреплённый объект должен быть ровно один: {after_attach}"
    )
    assert after_attach["world_count"] == 0, (
        f"После attach не должно быть дублирующего world CollisionObject: {after_attach}"
    )
    assert after_attach["link_name"] == "tcp", after_attach
    assert len(data["gazebo_after_attach"]) == 1, data["gazebo_after_attach"]
    assert data["gazebo_attach_id_same"] is True, data["gazebo_after_attach"]
    assert data["robot_stable_after_attach"] is True, (
        "Захват не должен физически смещать робота"
    )
    assert data["gazebo_attach_close"] is True, {
        "attach_pose": attach.get("pose"),
        "current_tcp_after_attach": data.get("current_tcp_after_attach"),
        "gazebo_after_attach": data.get("gazebo_after_attach"),
    }
    assert all(math.isfinite(v) for v in attach["pose"]), attach

    assert data.get("detach", {}).get("success") is True, data.get("detach", data)
    detach = data["detach"]
    assert detach["code"] == "OK", detach
    assert CYRILLIC.search(detach["message"]), detach["message"]
    assert detach["attached"] is False and detach["link_name"] == "", detach
    assert detach["revision"] > attach["revision"], (attach, detach)
    assert detach["entity_id"] == data["create"]["entity_id"], detach

    after_detach = data["planning_after_detach"]
    assert after_detach["attached_count"] == 0, (
        f"После detach не должно быть дублирующего attached-объекта: {after_detach}"
    )
    assert after_detach["world_count"] == 1, (
        f"После detach объект должен быть ровно один раз в мире: {after_detach}"
    )
    assert after_detach["world_pose"] is not None, after_detach
    assert len(data["gazebo_after_detach"]) == 1, data["gazebo_after_detach"]
    assert data["gazebo_detach_id_same"] is True, data["gazebo_after_detach"]
    assert data["gazebo_detach_close"] is True, data["gazebo_after_detach"]
    assert data["planning_detach_close"] is True, data
    assert data["cleanup"]["success"] is True, data["cleanup"]


# ---------------------------------------------------------------------------
# 4. Статический стол и отсутствие дублей робота
# ---------------------------------------------------------------------------

STATIC_SCENE_PROBE = PROBE_PRELUDE + r"""
try:
    from iiwa_msgs.srv import GetScene, GetSimulationStatus
    from moveit_msgs.msg import PlanningScene as MonitoredPlanningScene
    from moveit_msgs.srv import GetPlanningScene
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
except Exception as exc:
    print(json.dumps({"error": f"Отсутствует контрактный тип: {exc}"}, ensure_ascii=False))
    raise SystemExit(0)

rclpy.init()
node = Node("stage05_static_probe")
data = {"error": None}
try:
    status_client = node.create_client(GetSimulationStatus, "/simulation/status")
    get_scene_client = node.create_client(GetScene, "/scene/get_scene")
    planning_client = node.create_client(GetPlanningScene, "/get_planning_scene")
    if not all(wait_service(node, c, 8.0) for c in (status_client, get_scene_client)):
        data["error"] = "Сервисы /simulation/status или /scene/get_scene недоступны"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    status, last = wait_status(
        node,
        status_client,
        lambda resp: resp.success and resp.status.consistent and not resp.status.stale,
        timeout=15.0,
    )
    if status is None:
        data["error"] = f"Сцена не согласована: {last}"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    data["status"] = last
    get_scene_resp, err = call_service(node, get_scene_client, GetScene.Request(), timeout=8.0)
    if err:
        data["error"] = f"GetScene: {err}"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    data["get_scene"] = {
        "success": bool(get_scene_resp.success),
        "code": get_scene_resp.code,
        "revision": int(get_scene_resp.snapshot.revision),
        "epoch": int(get_scene_resp.snapshot.epoch),
        "consistent": bool(get_scene_resp.snapshot.consistent),
        "object_ids": [obj.id for obj in get_scene_resp.snapshot.objects],
    }
    scene, err = get_planning_scene(node, planning_client)
    if err:
        data["error"] = f"GetPlanningScene: {err}"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    ids = collision_object_ids(scene)
    table_objs = [obj for obj in scene.world.collision_objects if obj.id == "collaborative_robot_table"]
    data["planning"] = {
        "world_ids": ids,
        "table_count": ids.count("collaborative_robot_table"),
        "robot_duplicates": sorted(set(ids) & ROBOT_LINK_IDS),
        "attached_links": [
            item.link_name for item in scene.robot_state.attached_collision_objects
        ],
        "table_primitives": [
            {
                "type": int(p.type),
                "dimensions": round_vec(list(p.dimensions)),
            }
            for obj in table_objs for p in obj.primitives
        ],
        "table_pose": round_vec(object_pose(table_objs[0])) if table_objs else None,
    }
    data["gazebo_table"] = read_gazebo_pose("workspace", "collaborative_robot_table")

    # Поздний подписчик /monitored_planning_scene (как RViz MotionPlanning)
    # должен получить полный снимок со статикой, а не только пустые diff.
    monitored = {
        "total": 0,
        "diff_only": 0,
        "full": [],
    }

    def on_monitored(msg):
        monitored["total"] += 1
        ids = [obj.id for obj in msg.world.collision_objects]
        if bool(msg.is_diff):
            if not ids:
                monitored["diff_only"] += 1
            return
        monitored["full"].append({
            "ids": ids,
            "primitives": {
                obj.id: len(obj.primitives) for obj in msg.world.collision_objects
            },
            "robot_duplicates": sorted(set(ids) & ROBOT_LINK_IDS),
            "attached": [
                item.object.id for item in msg.robot_state.attached_collision_objects
            ],
        })

    qos_monitored = QoSProfile(
        depth=10,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )
    node.create_subscription(
        MonitoredPlanningScene, "/monitored_planning_scene", on_monitored, qos_monitored
    )
    deadline = time.monotonic() + 6.0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if any(
            "collaborative_robot_table" in item["ids"] and "d455_top" in item["ids"]
            for item in monitored["full"]
        ):
            break
    data["monitored"] = monitored
finally:
    node.destroy_node()
    rclpy.shutdown()

print(json.dumps(data, ensure_ascii=False))
"""


def test_static_table_in_planning_scene_once_without_robot_duplicates(
    installed_workspace: InstalledWorkspace,
    simulation_session: LaunchSession,
) -> None:
    """Статический стол один раз в Planning Scene; поздний RViz получает полный /monitored_planning_scene."""
    data = _run_ros_python(installed_workspace, simulation_session.env, STATIC_SCENE_PROBE, timeout=60)
    assert data.get("error") is None, data.get("error")
    get_scene = data["get_scene"]
    assert get_scene["success"] is True and get_scene["code"] == "OK", get_scene
    assert get_scene["consistent"] is True, get_scene
    assert get_scene["revision"] > 0 and get_scene["epoch"] > 0, get_scene

    planning = data["planning"]
    assert planning["table_count"] == 1, (
        f"Статический стол должен быть в Planning Scene один раз: {planning}"
    )
    assert not planning["robot_duplicates"], (
        f"Собственные звенья робота не должны дублироваться в Planning Scene: {planning['robot_duplicates']}"
    )
    assert planning["attached_links"] == [], planning
    dims = [tuple(p["dimensions"]) for p in planning["table_primitives"]]
    assert any(
        len(d) >= 3 and abs(d[0] - 1.28) <= 1e-3 and abs(d[1] - 1.08) <= 1e-3
        for d in dims
    ), f"В Planning Scene нет геометрии столешницы: {planning['table_primitives']}"
    assert planning["table_pose"] is not None, planning
    assert len(data["gazebo_table"]) == 1, data["gazebo_table"]
    table_pose = data["gazebo_table"][0]["pose"]
    assert max(abs(table_pose[0]), abs(table_pose[1])) <= 1e-3, table_pose
    assert abs(table_pose[2] + 0.007) <= 1e-3, table_pose
    assert abs(table_pose[5]) >= 0.9999 and abs(table_pose[6]) <= 1e-3, (
        f"Стол в Gazebo должен быть повёрнут на 180° вокруг Z: {table_pose}"
    )
    assert len({obj_id for obj_id in planning["world_ids"]}) == len(planning["world_ids"]), (
        f"В Planning Scene есть дубли id: {planning['world_ids']}"
    )

    monitored = data["monitored"]
    full_with_static = [
        item for item in monitored["full"]
        if "collaborative_robot_table" in item["ids"] and "d455_top" in item["ids"]
    ]
    assert full_with_static, (
        "Поздний подписчик /monitored_planning_scene не получил полный PlanningScene "
        f"со столом и d455_top; всего сообщений={monitored['total']}, "
        f"пустых diff={monitored['diff_only']}, full={monitored['full']}"
    )
    latest = full_with_static[-1]
    assert latest["ids"].count("collaborative_robot_table") == 1, latest
    assert latest["ids"].count("d455_top") == 1, latest
    assert not latest["robot_duplicates"], latest
    assert latest["attached"] == [], latest
    assert latest["primitives"].get("collaborative_robot_table") == 2, latest
    assert latest["primitives"].get("d455_top") == 1, latest


# ---------------------------------------------------------------------------
# 5. Согласованность: потеря моста и сброс мира
# ---------------------------------------------------------------------------

CONSISTENCY_SETUP_PROBE = PROBE_PRELUDE + r"""
from geometry_msgs.msg import Pose, Point, Quaternion, Vector3

try:
    from iiwa_msgs.srv import CreateSceneObject, GetSimulationStatus
except Exception as exc:
    print(json.dumps({"error": f"Отсутствует контрактный тип: {exc}"}, ensure_ascii=False))
    raise SystemExit(0)

rclpy.init()
node = Node("stage05_consistency_setup")
data = {"error": None}
try:
    status_client = node.create_client(GetSimulationStatus, "/simulation/status")
    create_client = node.create_client(CreateSceneObject, "/scene/create_object")
    if not wait_service(node, status_client, 8.0) or not wait_service(node, create_client, 8.0):
        data["error"] = "Сервисы /simulation/status или /scene/create_object недоступны"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    status, last = wait_status(
        node,
        status_client,
        lambda resp: resp.success and resp.status.consistent and not resp.status.stale,
        timeout=15.0,
    )
    if status is None:
        data["error"] = f"Сцена не согласована: {last}"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    request = CreateSceneObject.Request()
    request.object.id = "consistency_box"
    request.object.shape = "box"
    request.object.dimensions = Vector3(x=0.1, y=0.1, z=0.1)
    pose = Pose()
    pose.position = Point(x=0.15, y=0.30, z=0.55)
    pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
    request.object.pose = pose
    request.object.is_static = True
    response, err = call_service(node, create_client, request, timeout=12.0)
    if err:
        data["error"] = f"CreateSceneObject: {err}"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    data["create"] = {
        "success": bool(response.success),
        "code": response.code,
        "revision": int(response.revision),
        "epoch": int(response.epoch),
        "gazebo_name": response.object.gazebo_name,
        "pose": round_vec(object_pose(response.object)),
        "status": last,
    }
finally:
    node.destroy_node()
    rclpy.shutdown()
print(json.dumps(data, ensure_ascii=False))
"""


CONSISTENCY_LOST_PROBE = PROBE_PRELUDE + r"""
from geometry_msgs.msg import Pose, Point, Quaternion, Vector3

try:
    from iiwa_msgs.srv import GetSimulationStatus, UpdateSceneObject
except Exception as exc:
    print(json.dumps({"error": f"Отсутствует контрактный тип: {exc}"}, ensure_ascii=False))
    raise SystemExit(0)

rclpy.init()
node = Node("stage05_consistency_lost")
data = {"error": None}
try:
    status_client = node.create_client(GetSimulationStatus, "/simulation/status")
    update_client = node.create_client(UpdateSceneObject, "/scene/update_object")
    if not wait_service(node, status_client, 8.0):
        data["error"] = "Сервис /simulation/status недоступен"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    stale_status, last = wait_status(
        node,
        status_client,
        lambda resp: resp.success and not resp.status.consistent and resp.status.stale,
        timeout=8.0,
    )
    data["stale_status"] = last
    if update_client.service_is_ready() or wait_service(node, update_client, 1.0):
        request = UpdateSceneObject.Request()
        request.object.id = "consistency_box"
        request.object.shape = "box"
        request.object.dimensions = Vector3(x=0.1, y=0.1, z=0.1)
        pose = Pose()
        pose.position = Point(x=0.15, y=0.50, z=0.55)
        pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
        request.object.pose = pose
        request.object.is_static = True
        response, err = call_service(node, update_client, request, timeout=4.0)
        if response is not None:
            data["update"] = {
                "success": bool(response.success),
                "code": response.code,
                "message": response.message,
                "revision": int(response.revision),
                "epoch": int(response.epoch),
                "status": {
                    "consistent": bool(response.status.consistent),
                    "stale": bool(response.status.stale),
                    "bridge_state": response.status.bridge_state,
                    "code": response.status.code,
                },
            }
        else:
            data["update"] = {"error": err}
    else:
        data["update"] = {"error": "SERVICE_UNAVAILABLE"}
    data["after_failed_update"] = wait_status(
        node,
        status_client,
        lambda resp: resp.success and not resp.status.consistent,
        timeout=2.0,
    )[1]
finally:
    node.destroy_node()
    rclpy.shutdown()
print(json.dumps(data, ensure_ascii=False))
"""


CONSISTENCY_RECOVER_PROBE = PROBE_PRELUDE + r"""
try:
    from iiwa_msgs.srv import GetSimulationStatus, ValidatePlan
    from moveit_msgs.srv import GetPlanningScene
except Exception as exc:
    print(json.dumps({"error": f"Отсутствует контрактный тип: {exc}"}, ensure_ascii=False))
    raise SystemExit(0)

rclpy.init()
node = Node("stage05_consistency_recover")
data = {"error": None}
try:
    status_client = node.create_client(GetSimulationStatus, "/simulation/status")
    validate_client = node.create_client(ValidatePlan, "/scene/validate_plan")
    scene_client = node.create_client(GetPlanningScene, "/get_planning_scene")
    if not all(wait_service(node, c, 8.0) for c in (status_client, validate_client)):
        data["error"] = "Сервисы /simulation/status или /scene/validate_plan недоступны"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    recovered, last = wait_status(
        node,
        status_client,
        lambda resp: resp.success and resp.status.consistent and not resp.status.stale and resp.status.bridge_state == "connected",
        timeout=15.0,
    )
    data["recovered_status"] = last
    request = ValidatePlan.Request()
    request.revision = __OLD_REV__
    request.epoch = __OLD_EPOCH__
    validate_resp, err = call_service(node, validate_client, request, timeout=6.0)
    if err:
        data["error"] = f"ValidatePlan: {err}"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    data["old_token"] = {
        "valid": bool(validate_resp.valid),
        "code": validate_resp.code,
        "message": validate_resp.message,
        "revision": int(validate_resp.revision),
        "epoch": int(validate_resp.epoch),
    }
    scene, err = get_planning_scene(node, scene_client)
    if err:
        data["error"] = f"GetPlanningScene: {err}"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    data["planning_ids"] = collision_object_ids(scene)
    data["gazebo_obj"] = read_gazebo_pose("workspace", "__GAZEBO_NAME__")
finally:
    node.destroy_node()
    rclpy.shutdown()
print(json.dumps(data, ensure_ascii=False))
"""


CONSISTENCY_RESET_PROBE = PROBE_PRELUDE + r"""
from rosgraph_msgs.msg import Clock
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

try:
    from iiwa_msgs.srv import ControlSimulation, GetSimulationStatus, ValidatePlan
    from moveit_msgs.srv import GetPlanningScene
except Exception as exc:
    print(json.dumps({"error": f"Отсутствует контрактный тип: {exc}"}, ensure_ascii=False))
    raise SystemExit(0)

rclpy.init()
node = Node("stage05_consistency_reset")
data = {"error": None}
try:
    status_client = node.create_client(GetSimulationStatus, "/simulation/status")
    control_client = node.create_client(ControlSimulation, "/simulation/control")
    validate_client = node.create_client(ValidatePlan, "/scene/validate_plan")
    scene_client = node.create_client(GetPlanningScene, "/get_planning_scene")
    if not all(wait_service(node, c, 8.0) for c in (status_client, control_client, validate_client)):
        data["error"] = "Сервисы /simulation/* или /scene/validate_plan недоступны"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    clocks = []
    qos_clock = QoSProfile(
        depth=5,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )
    node.create_subscription(
        Clock,
        "/clock",
        lambda m: clocks.append(m.clock.sec + m.clock.nanosec * 1e-9),
        qos_clock,
    )
    spin_for(node, 0.5)
    clock_deadline = time.monotonic() + 3.0
    while not clocks and time.monotonic() < clock_deadline:
        spin_for(node, 0.1)
    before, last = wait_status(
        node,
        status_client,
        lambda resp: resp.success and resp.status.consistent and not resp.status.stale,
        timeout=10.0,
    )
    if before is None:
        data["error"] = f"Сцена не согласована до сброса: {last}"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    spin_for(node, 0.2)
    clock_before = max(clocks) if clocks else 0.0
    clocks.clear()
    data["before"] = {
        "revision": int(before.status.revision),
        "epoch": int(before.status.epoch),
        "clock": clock_before,
        "object_count": int(before.status.object_count),
    }
    control_request = ControlSimulation.Request()
    control_request.operation = "reset"
    reset_resp, err = call_service(node, control_client, control_request, timeout=12.0)
    if err:
        data["error"] = f"ControlSimulation reset: {err}"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    data["reset_response"] = {
        "success": bool(reset_resp.success),
        "code": reset_resp.code,
        "message": reset_resp.message,
        "revision": int(reset_resp.status.revision),
        "epoch": int(reset_resp.status.epoch),
        "status_consistent": bool(reset_resp.status.consistent),
        "status_stale": bool(reset_resp.status.stale),
        "status_code": reset_resp.status.code,
        "status_message": reset_resp.status.message,
        "status_epoch": int(reset_resp.status.epoch),
        "status_revision": int(reset_resp.status.revision),
        "status_speed_factor": float(reset_resp.status.speed_factor),
    }
    immediate, immediate_last = wait_status(
        node,
        status_client,
        lambda resp: resp.success,
        timeout=3.0,
    )
    data["immediate"] = immediate_last
    recovered, last = wait_status(
        node,
        status_client,
        lambda resp: resp.success and resp.status.consistent and not resp.status.stale,
        timeout=15.0,
    )
    data["recovered"] = last
    spin_for(node, 0.3)
    clock_after = max(clocks) if clocks else None
    data["clock_after"] = clock_after
    data["clock_after_reset"] = min(clocks) if clocks else None
    if recovered is not None:
        old_token = ValidatePlan.Request()
        old_token.revision = int(before.status.revision)
        old_token.epoch = int(before.status.epoch)
        validate_resp, err = call_service(node, validate_client, old_token, timeout=6.0)
        if err:
            data["error"] = f"ValidatePlan: {err}"
            print(json.dumps(data, ensure_ascii=False))
            raise SystemExit(0)
        data["old_token"] = {
            "valid": bool(validate_resp.valid),
            "code": validate_resp.code,
            "message": validate_resp.message,
            "revision": int(validate_resp.revision),
            "epoch": int(validate_resp.epoch),
        }
        scene, err = get_planning_scene(node, scene_client)
        if err:
            data["error"] = f"GetPlanningScene: {err}"
            print(json.dumps(data, ensure_ascii=False))
            raise SystemExit(0)
        ids = collision_object_ids(scene)
        data["planning_after_reset"] = {
            "ids": ids,
            "consistency_box_count": ids.count("consistency_box"),
            "table_count": ids.count("collaborative_robot_table"),
        }
        data["gazebo_after_reset"] = read_gazebo_pose("workspace", "__GAZEBO_NAME__")
        data["gazebo_table_after_reset"] = read_gazebo_pose("workspace", "collaborative_robot_table")
finally:
    node.destroy_node()
    rclpy.shutdown()
print(json.dumps(data, ensure_ascii=False))
"""


def test_consistency_bridge_loss_and_world_reset(
    installed_workspace: InstalledWorkspace,
    simulation_session: LaunchSession,
) -> None:
    """«Согласованность»: потеря моста, восстановление, сброс и эпоха мира."""
    setup = _run_ros_python(installed_workspace, simulation_session.env, CONSISTENCY_SETUP_PROBE, timeout=60)
    assert setup.get("error") is None, setup.get("error")
    created = setup["create"]
    assert created["success"] is True and created["code"] == "OK", created
    old_rev = created["revision"]
    old_epoch = created["epoch"]
    gazebo_name = created["gazebo_name"]
    original_pose = created["pose"]

    bridge_pid = _find_process(
        simulation_session.partition,
        "ros_gz_bridge",
        "ControlWorld",
        "gazebo_bridge",
    )
    os.kill(bridge_pid, signal.SIGSTOP)
    try:
        lost = _run_ros_python(
            installed_workspace,
            simulation_session.env,
            CONSISTENCY_LOST_PROBE,
            timeout=40,
        )
    finally:
        os.kill(bridge_pid, signal.SIGCONT)

    assert lost.get("error") is None, lost.get("error")
    stale = lost["stale_status"]
    assert stale is not None, lost
    assert stale["consistent"] is False and stale["stale"] is True, stale
    assert stale["bridge_state"] == "lost", stale
    assert stale["code"] == "BRIDGE_LOST", stale
    assert CYRILLIC.search(stale["message"]), stale["message"]
    update = lost["update"]
    if "error" in update:
        assert update["error"] in ("SERVICE_UNAVAILABLE", "SERVICE_TIMEOUT"), update
    else:
        assert update["success"] is False, update
        assert update["code"] not in ("OK",), update
        assert CYRILLIC.search(update["message"]), update["message"]
    after_failed = lost["after_failed_update"]
    assert after_failed["consistent"] is False and after_failed["stale"] is True, after_failed

    recover_code = (
        CONSISTENCY_RECOVER_PROBE
        .replace("__OLD_REV__", str(old_rev))
        .replace("__OLD_EPOCH__", str(old_epoch))
        .replace("__GAZEBO_NAME__", gazebo_name)
    )
    recovered = _run_ros_python(installed_workspace, simulation_session.env, recover_code, timeout=60)
    assert recovered.get("error") is None, recovered.get("error")
    recovered_status = recovered["recovered_status"]
    assert recovered_status is not None, recovered
    assert recovered_status["consistent"] is True and recovered_status["stale"] is False, recovered_status
    assert recovered_status["bridge_state"] == "connected", recovered_status
    assert recovered_status["revision"] > old_rev, (recovered_status, old_rev)
    assert recovered_status["epoch"] == old_epoch, (recovered_status, old_epoch)
    old_token = recovered["old_token"]
    assert old_token["valid"] is False and old_token["code"] == "STALE_SCENE_REVISION", old_token
    assert CYRILLIC.search(old_token["message"]), old_token["message"]
    assert recovered["planning_ids"].count("consistency_box") == 1, recovered["planning_ids"]
    assert len(recovered["gazebo_obj"]) == 1, recovered["gazebo_obj"]
    assert pose_close(recovered["gazebo_obj"][0]["pose"], planning_to_gazebo_from_list(original_pose)), (
        "После восстановления моста объект не должен самовольно перемещаться"
    )

    reset_code = (
        CONSISTENCY_RESET_PROBE.replace("__GAZEBO_NAME__", gazebo_name)
    )
    reset = _run_ros_python(installed_workspace, simulation_session.env, reset_code, timeout=90)
    assert reset.get("error") is None, reset.get("error")
    before = reset["before"]
    response = reset["reset_response"]
    assert response["success"] is True, response
    assert response["epoch"] == before["epoch"] + 1, (before, response)
    assert response["status_epoch"] == before["epoch"] + 1, response
    assert response["status_consistent"] is False and response["status_stale"] is True, response
    assert response["status_code"] == "WORLD_RESET", response
    assert CYRILLIC.search(response["status_message"]), response["status_message"]
    immediate = reset["immediate"]
    assert immediate is not None, reset
    assert immediate["epoch"] == before["epoch"] + 1, immediate
    assert immediate["consistent"] is False and immediate["stale"] is True, immediate

    recovered_reset = reset["recovered"]
    assert recovered_reset is not None, reset
    assert recovered_reset["consistent"] is True and recovered_reset["stale"] is False, recovered_reset
    assert recovered_reset["epoch"] == before["epoch"] + 1, recovered_reset
    assert recovered_reset["revision"] > before["revision"], (before, recovered_reset)
    assert before["clock"] > 0.0, before
    assert reset["clock_after_reset"] is not None, reset
    assert reset["clock_after_reset"] <= before["clock"] + 1e-3, (
        f"После сброса /clock должен вернуться назад или совпасть: {before['clock']} -> {reset['clock_after_reset']}"
    )
    old_token = reset["old_token"]
    assert old_token["valid"] is False, old_token
    assert old_token["code"] == "STALE_SCENE_EPOCH", old_token
    assert CYRILLIC.search(old_token["message"]), old_token["message"]
    planning_after = reset["planning_after_reset"]
    assert planning_after["consistency_box_count"] == 0, planning_after
    assert planning_after["table_count"] == 1, planning_after
    assert reset["gazebo_after_reset"] == [], (
        f"После сброса мира прежний объект не должен возобновляться: {reset['gazebo_after_reset']}"
    )
    assert len(reset["gazebo_table_after_reset"]) == 1, reset["gazebo_table_after_reset"]


TRIPLE_RESET_PROBE = PROBE_PRELUDE + r"""
try:
    from iiwa_msgs.srv import ControlSimulation, GetSimulationStatus, GetScene, ValidatePlan, CreateSceneObject
    from controller_manager_msgs.srv import ListControllers
    from geometry_msgs.msg import Pose, Point, Quaternion, Vector3
    from moveit_msgs.srv import GetPlanningScene
except Exception as exc:
    print(json.dumps({"error": f"Отсутствует контрактный тип: {exc}"}, ensure_ascii=False))
    raise SystemExit(0)

rclpy.init()
node = Node("stage05_triple_reset")
data = {"error": None, "iterations": []}
try:
    status_client = node.create_client(GetSimulationStatus, "/simulation/status")
    control_client = node.create_client(ControlSimulation, "/simulation/control")
    scene_client = node.create_client(GetScene, "/scene/get_scene")
    validate_client = node.create_client(ValidatePlan, "/scene/validate_plan")
    create_client = node.create_client(CreateSceneObject, "/scene/create_object")
    controllers_client = node.create_client(ListControllers, "/controller_manager/list_controllers")
    planning_client = node.create_client(GetPlanningScene, "/get_planning_scene")
    if not all(wait_service(node, c, 10.0) for c in (
        status_client, control_client, scene_client, validate_client, create_client,
        controllers_client, planning_client,
    )):
        data["error"] = "Сервисы сцены/контроллеров/планирования недоступны"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)

    initial, initial_last = wait_status(
        node, status_client,
        lambda resp: resp.success and resp.status.consistent and not resp.status.stale,
        timeout=25.0,
    )
    if initial is None:
        data["error"] = f"Сцена не согласована до первого сброса: {initial_last}"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)

    old_box = "triple_reset_old_box"
    create_req = CreateSceneObject.Request()
    create_req.object.id = old_box
    create_req.object.shape = "box"
    create_req.object.dimensions = Vector3(x=0.06, y=0.06, z=0.06)
    create_req.object.pose.position = Point(x=1.1, y=1.1, z=1.0)
    create_req.object.pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
    create_req.object.is_static = True
    create_resp, err = call_service(node, create_client, create_req, timeout=45.0)
    if err or not create_resp.success:
        data["error"] = f"Не удалось создать объект перед сбросами: {err or create_resp.message}"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)

    for iteration in range(1, 4):
        before, last = wait_status(
            node, status_client,
            lambda resp: resp.success and resp.status.consistent and not resp.status.stale,
            timeout=25.0,
        )
        if before is None:
            data["error"] = f"Сцена не согласована до сброса {iteration}: {last}"
            break
        old_epoch = int(before.status.epoch)
        old_rev = int(before.status.revision)
        req = ControlSimulation.Request()
        req.operation = "reset"
        resp, err = call_service(node, control_client, req, timeout=20.0)
        if err or not resp.success:
            data["error"] = f"Сброс {iteration} отклонён: {err or resp.code + ': ' + resp.message}"
            break
        reset_info = {
            "iteration": iteration,
            "epoch": int(resp.status.epoch),
            "code": str(resp.code),
            "status_code": str(resp.status.code),
            "status_consistent": bool(resp.status.consistent),
            "status_stale": bool(resp.status.stale),
            "status_message": str(resp.status.message),
        }
        if int(resp.status.epoch) != old_epoch + 1:
            data["error"] = f"Сброс {iteration} вернул неверную эпоху: {old_epoch} -> {resp.status.epoch}"
            break
        after, last = wait_status(
            node, status_client,
            lambda r: (
                r.success
                and r.status.consistent
                and not r.status.stale
                and int(r.status.epoch) == old_epoch + 1
            ),
            timeout=30.0,
        )
        if after is None:
            data["error"] = f"Восстановление после сброса {iteration} не подтверждено: {last}"
            break
        reset_info["revision"] = int(after.status.revision)
        reset_info["revision_grew"] = int(after.status.revision) > old_rev
        scene_resp, err = call_service(node, scene_client, GetScene.Request(), timeout=10.0)
        if err or not scene_resp.success:
            data["error"] = f"GetScene после сброса {iteration}: {err or scene_resp.message}"
            break
        ids = [str(obj.id) for obj in scene_resp.snapshot.objects]
        reset_info["object_ids"] = ids
        reset_info["barrier_count"] = ids.count("barrier_1")
        reset_info["column_count"] = ids.count("column_1")
        reset_info["old_box_count"] = ids.count(old_box)
        current = ValidatePlan.Request()
        current.revision = int(after.status.revision)
        current.epoch = int(after.status.epoch)
        current_resp, err = call_service(node, validate_client, current, timeout=10.0)
        old_req = ValidatePlan.Request()
        old_req.revision = old_rev
        old_req.epoch = old_epoch
        old_resp, err2 = call_service(node, validate_client, old_req, timeout=10.0)
        reset_info["current_valid"] = bool(current_resp and current_resp.valid)
        reset_info["current_code"] = str(current_resp.code) if current_resp else err
        reset_info["old_valid"] = bool(old_resp and old_resp.valid)
        reset_info["old_code"] = str(old_resp.code) if old_resp else err2
        ctrl_resp, err3 = call_service(node, controllers_client, ListControllers.Request(), timeout=10.0)
        states = {
            str(item.name): str(item.state)
            for item in (ctrl_resp.controller if ctrl_resp else [])
        }
        reset_info["controllers"] = states
        planning = get_planning_scene(node, planning_client)
        scene_msg, plan_err = planning if isinstance(planning, tuple) else (planning, None)
        if scene_msg is not None:
            plan_ids = collision_object_ids(scene_msg)
            reset_info["plan_barrier_count"] = plan_ids.count("barrier_1")
            reset_info["plan_column_count"] = plan_ids.count("column_1")
            reset_info["plan_table_count"] = plan_ids.count("collaborative_robot_table")
            reset_info["plan_old_box_count"] = plan_ids.count(old_box)
        data["iterations"].append(reset_info)
finally:
    node.destroy_node()
    rclpy.shutdown()
print(json.dumps(data, ensure_ascii=False))
"""


def test_repeated_world_reset_restores_controllers_and_scene(
    installed_workspace: InstalledWorkspace,
    simulation_session: LaunchSession,
) -> None:
    """Три сброса мира подряд восстанавливают контроллеры, сцену и профиль без дублей."""
    data = _run_ros_python(
        installed_workspace, simulation_session.env, TRIPLE_RESET_PROBE, timeout=180
    )
    assert data.get("error") is None, data.get("error")
    assert len(data["iterations"]) == 3, data
    for item in data["iterations"]:
        assert item["code"] == "WORLD_RESET", item
        assert item["status_code"] == "WORLD_RESET", item
        assert item["status_consistent"] is False and item["status_stale"] is True, item
        assert CYRILLIC.search(item["status_message"]), item
        assert item["revision_grew"] is True, item
        assert item["barrier_count"] == 1 and item["column_count"] == 1, item
        assert item["old_box_count"] == 0, item
        assert item["current_valid"] is True and item["current_code"] == "OK", item
        assert item["old_valid"] is False and item["old_code"] == "STALE_SCENE_EPOCH", item
        assert item["controllers"].get("joint_state_broadcaster") == "active", item
        assert item["controllers"].get("iiwa_arm_controller") == "active", item
        assert item.get("plan_barrier_count") == 1, item
        assert item.get("plan_column_count") == 1, item
        assert item.get("plan_table_count") == 1, item
        assert item.get("plan_old_box_count") == 0, item


DYNAMIC_FREE_PROBE = PROBE_PRELUDE + r"""
try:
    from iiwa_msgs.srv import (
        CreateSceneObject, DeleteSceneObject, GetScene, GetSimulationStatus,
        ValidatePlan, ControlSimulation,
    )
    from geometry_msgs.msg import Pose, Point, Quaternion, Vector3
    from moveit_msgs.srv import GetPlanningScene
except Exception as exc:
    print(json.dumps({"error": f"Отсутствует контрактный тип: {exc}"}, ensure_ascii=False))
    raise SystemExit(0)

rclpy.init()
node = Node("stage05_dynamic_free")
data = {"error": None}
try:
    status_client = node.create_client(GetSimulationStatus, "/simulation/status")
    scene_client = node.create_client(GetScene, "/scene/get_scene")
    create_client = node.create_client(CreateSceneObject, "/scene/create_object")
    delete_client = node.create_client(DeleteSceneObject, "/scene/delete_object")
    planning_client = node.create_client(GetPlanningScene, "/get_planning_scene")
    validate_client = node.create_client(ValidatePlan, "/scene/validate_plan")
    if not all(wait_service(node, c, 10.0) for c in (
        status_client, scene_client, create_client, delete_client,
        planning_client, validate_client,
    )):
        data["error"] = "Сервисы сцены недоступны"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    assert wait_status(
        node, status_client,
        lambda r: r.success and r.status.consistent and not r.status.stale,
        timeout=25.0,
    )[0] is not None

    object_id = "stage05_free_sphere"
    create_req = CreateSceneObject.Request()
    create_req.object.id = object_id
    create_req.object.shape = "sphere"
    create_req.object.dimensions = Vector3(x=0.06, y=0.06, z=0.06)
    create_req.object.pose.position = Point(x=1.05, y=0.0, z=-0.25)
    create_req.object.pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
    create_req.object.frame_id = "world"
    create_req.object.is_static = False
    create_req.object.collision_enabled = True
    created, err = call_service(node, create_client, create_req, timeout=45.0)
    if err or not created.success:
        data["error"] = f"Создание свободной сферы отклонено: {err or created.code + ': ' + created.message}"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    data["gazebo_name"] = str(created.object.gazebo_name)
    data["create_revision"] = int(created.revision)

    def snapshot_pose():
        scene, s_err = call_service(node, scene_client, GetScene.Request(), timeout=10.0)
        if s_err or scene is None or not scene.success:
            return None, None, None
        for obj in scene.snapshot.objects:
            if str(obj.id) == object_id:
                return scene, [float(v) for v in (
                    obj.pose.position.x, obj.pose.position.y, obj.pose.position.z,
                    obj.pose.orientation.x, obj.pose.orientation.y,
                    obj.pose.orientation.z, obj.pose.orientation.w,
                )], obj
        return scene, None, None

    # Ждём остановки сферы после падения на опору.
    stable = None
    previous = None
    deadline = time.monotonic() + 12.0
    settled = 0
    while time.monotonic() < deadline:
        spin_for(node, 0.25)
        scene, pose, obj = snapshot_pose()
        if pose is None:
            previous = None
            settled = 0
            continue
        if previous is not None:
            dpos = math.sqrt(sum((pose[i] - previous[i]) ** 2 for i in range(3)))
            if dpos < 2e-4:
                settled += 1
            else:
                settled = 0
        previous = pose
        if settled >= 4:
            stable = (scene, pose, obj)
            break
    if stable is None:
        data["error"] = "Свободная сфера не подтвердила остановку в пределах ожидания"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    scene_stable, stable_pose, stable_obj = stable
    data["stable_pose"] = stable_pose
    data["stable_stamp"] = [int(stable_obj.stamp.sec), int(stable_obj.stamp.nanosec)]
    data["stable_revision"] = int(scene_stable.snapshot.revision)
    data["stable_consistent"] = bool(scene_stable.snapshot.consistent)
    data["stable_entity_id"] = int(stable_obj.gazebo_entity_id)
    data["gazebo_pose"] = read_gazebo_pose("workspace", data["gazebo_name"])
    data["gazebo_pose"] = data["gazebo_pose"][0] if data["gazebo_pose"] else None

    # В покое ревизия не должна расти без значимого смещения.
    spin_for(node, 1.0)
    scene_after, pose_after, _obj_after = snapshot_pose()
    data["after_rest_revision"] = int(scene_after.snapshot.revision) if scene_after else None
    data["after_rest_pose_delta"] = (
        math.sqrt(sum((pose_after[i] - stable_pose[i]) ** 2 for i in range(3)))
        if pose_after is not None else None
    )

    planning_scene, plan_err = get_planning_scene(node, planning_client)
    plan_match = None
    if planning_scene is not None:
        for item in planning_scene.world.collision_objects:
            if str(item.id) == object_id:
                plan_match = [float(v) for v in (
                    item.pose.position.x, item.pose.position.y, item.pose.position.z,
                    item.pose.orientation.x, item.pose.orientation.y,
                    item.pose.orientation.z, item.pose.orientation.w,
                )]
                break
    data["planning_pose"] = plan_match
    data["planning_count"] = (
        len([item for item in planning_scene.world.collision_objects if str(item.id) == object_id])
        if planning_scene is not None else 0
    )
    status_resp, _serr = call_service(node, status_client, GetSimulationStatus.Request(), timeout=8.0)
    if status_resp is not None:
        data["status_code"] = str(status_resp.status.code)
        data["status_message"] = str(status_resp.status.message)
        data["status_consistent"] = bool(status_resp.status.consistent)
        data["status_stale"] = bool(status_resp.status.stale)
    data["scene_code"] = str(scene_after.snapshot.code) if scene_after else None
    data["scene_message"] = str(scene_after.snapshot.message) if scene_after else None

    delete_req = DeleteSceneObject.Request()
    delete_req.id = object_id
    deleted, del_err = call_service(node, delete_client, delete_req, timeout=45.0)
    data["delete_success"] = bool(deleted and deleted.success)
    data["delete_code"] = str(deleted.code) if deleted else del_err
finally:
    node.destroy_node()
    rclpy.shutdown()
print(json.dumps(data, ensure_ascii=False))
"""


def test_dynamic_free_body_tracks_gazebo_and_keeps_revision_in_rest(
    installed_workspace: InstalledWorkspace,
    simulation_session: LaunchSession,
) -> None:
    """Свободная сфера падает на опору, синхронизируется с MoveIt и не меняет ревизию в покое."""
    data = _run_ros_python(
        installed_workspace, simulation_session.env, DYNAMIC_FREE_PROBE, timeout=120
    )
    assert data.get("error") is None, data.get("error")
    assert data["stable_consistent"] is True, data
    assert data["stable_revision"] > data["create_revision"], data
    assert data["stable_entity_id"] > 0, data
    assert data["gazebo_pose"] is not None, data
    expected_gz = planning_to_gazebo_from_list(data["stable_pose"])
    gz_pose = data["gazebo_pose"]["pose"]
    assert pose_close(expected_gz, gz_pose, 1e-3, 1e-2), (
        f"Поза сферы в реестре не совпадает с Gazebo: {expected_gz} vs {gz_pose}"
    )
    assert data["planning_count"] == 1, data
    assert data["planning_pose"] is not None, data
    assert pose_close(data["planning_pose"], data["stable_pose"], 1e-3, 1e-2), data
    assert data["after_rest_revision"] == data["stable_revision"], data
    assert data["after_rest_pose_delta"] is not None and data["after_rest_pose_delta"] <= 1e-3, data
    assert data["delete_success"] is True, data


def planning_to_gazebo_from_list(pose: list[float]) -> list[float]:
    """Переводит позу планирования в кадр Gazebo (база: +0.25, yaw π)."""
    x, y, z, qx, qy, qz, qw = (float(v) for v in pose)
    # Rz(π) переводит (x, y) в (−x, −y); q_base * q_pose = (−qy, qx, qw, −qz).
    return [
        BASE_XYZ[0] - x,
        BASE_XYZ[1] - y,
        BASE_XYZ[2] + z,
        -qy,
        qx,
        qw,
        -qz,
    ]


def pose_close(actual: list[float], expected: list[float], pos_tol: float = 3e-3, ang_tol: float = 2e-2) -> bool:
    """Сравнивает две позы по положению и углу поворота."""
    dpos = math.sqrt(sum((actual[i] - expected[i]) ** 2 for i in range(3)))
    dot = abs(sum(actual[3 + i] * expected[3 + i] for i in range(4)))
    dot = max(-1.0, min(1.0, dot))
    angle = 2.0 * math.acos(dot)
    return dpos <= pos_tol and angle <= ang_tol


# ---------------------------------------------------------------------------
# 6. Физический режим отклоняет операции симуляции
# ---------------------------------------------------------------------------

REAL_MODE_PROBE = PROBE_PRELUDE + r"""
try:
    from iiwa_msgs.srv import ControlSimulation, CreateSceneObject, GetSimulationStatus
    from geometry_msgs.msg import Pose, Point, Quaternion, Vector3
except Exception as exc:
    print(json.dumps({"error": f"Отсутствует контрактный тип: {exc}"}, ensure_ascii=False))
    raise SystemExit(0)

rclpy.init()
node = Node("stage05_real_mode_probe")
data = {"error": None}
try:
    status_client = node.create_client(GetSimulationStatus, "/simulation/status")
    control_client = node.create_client(ControlSimulation, "/simulation/control")
    create_client = node.create_client(CreateSceneObject, "/scene/create_object")
    if not wait_service(node, status_client, 10.0):
        data["error"] = "Сервис /simulation/status недоступен в физическом режиме"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    status_resp, err = call_service(node, status_client, GetSimulationStatus.Request(), timeout=5.0)
    if err:
        data["error"] = f"GetSimulationStatus: {err}"
        print(json.dumps(data, ensure_ascii=False))
        raise SystemExit(0)
    data["status"] = {
        "success": bool(status_resp.success),
        "code": status_resp.code,
        "message": status_resp.message,
        "mode": status_resp.status.mode,
        "in_simulation": bool(status_resp.status.in_simulation),
        "bridge_state": status_resp.status.bridge_state,
    }
    operations = {}
    if wait_service(node, control_client, 5.0):
        for op in ("pause", "resume", "step", "reset", "set_speed_factor"):
            request = ControlSimulation.Request()
            request.operation = op
            if op == "set_speed_factor":
                request.speed_factor = 2.0
            response, err = call_service(node, control_client, request, timeout=5.0)
            operations[op] = {
                "error": err,
                "success": bool(response.success) if response else False,
                "code": response.code if response else "",
                "message": response.message if response else "",
            }
    else:
        operations["pause"] = {"error": "SERVICE_UNAVAILABLE"}
    data["operations"] = operations
    # Операции объектов сцены в режиме real принадлежат узлу iiwa_scene;
    # здесь проверяется только отказ управления симулятором у iiwa_simulation.
    data["scene_create_service_ready"] = bool(wait_service(node, create_client, 1.0))
finally:
    node.destroy_node()
    rclpy.shutdown()
print(json.dumps(data, ensure_ascii=False))
"""


def test_physical_mode_rejects_simulation_operations_with_russian_reason(
    installed_workspace: InstalledWorkspace,
) -> None:
    """На железе (mode=real) операции симуляции отклоняются русской причиной и кодом."""
    executable = installed_workspace.install / "iiwa_simulation" / "lib" / "iiwa_simulation" / "iiwa_simulation"
    if not executable.is_file():
        pytest.fail(
            f"Исполняемый файл узла iiwa_simulation не установлен: {executable}. "
            "Отсутствует контрактный пакет этапа 05."
        )
    workdir = installed_workspace.root / "real_mode"
    workdir.mkdir(parents=True, exist_ok=True)
    env = _clean_env(workdir)
    domain = str(210 + (uuid.uuid4().int % 20))
    env.update({
        "ROS_DOMAIN_ID": domain,
        "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
    })
    command = (
        "set -e\n"
        "source /opt/ros/jazzy/setup.bash\n"
        f"source '{installed_workspace.install}/setup.bash'\n"
        "exec ros2 run iiwa_simulation iiwa_simulation "
        f"--ros-args -r __node:=iiwa_simulation -p mode:=real"
    )
    log_path = workdir / "real_node.log"
    log_handle = open(log_path, "w", encoding="utf-8")
    proc = subprocess.Popen(
        ["bash", "--noprofile", "--norc", "-c", command],
        cwd=workdir,
        env=env,
        stdout=log_handle,
        stderr=subprocess.STDOUT,
        start_new_session=True,
        text=True,
    )
    try:
        # Даём узлу подняться; если процесса нет — это контрактный отказ пакета.
        time.sleep(0.8)
        if proc.poll() is not None:
            log_handle.flush()
            pytest.fail(
                "Узел iiwa_simulation в физическом режиме завершился до обслуживания запросов.\n"
                + log_path.read_text(encoding="utf-8", errors="replace")
            )
        data = _run_ros_python(installed_workspace, env, REAL_MODE_PROBE, timeout=40)
    finally:
        if proc.poll() is None:
            try:
                os.killpg(proc.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                proc.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                proc.wait(timeout=3.0)
        log_handle.close()

    assert data.get("error") is None, data.get("error")
    status = data["status"]
    assert status["success"] is True, status
    assert status["mode"] == "real" and status["in_simulation"] is False, status
    assert status["bridge_state"] == "not_applicable", status
    operations = data["operations"]
    for op in ("pause", "resume", "step", "reset", "set_speed_factor"):
        item = operations[op]
        assert item.get("error") is None, (op, item)
        assert item["success"] is False, (op, item)
        assert item["code"] == "SIMULATION_DISABLED", (op, item)
        assert CYRILLIC.search(item["message"]), (op, item)
        assert "симуляц" in item["message"].lower(), (op, item)
    assert data.get("scene_create_service_ready") is False, (
        "Узел iiwa_simulation больше не владеет сервисами /scene/*"
    )


# ---------------------------------------------------------------------------
# 7. Чистый префикс установки
# ---------------------------------------------------------------------------

CLEAN_PREFIX_PROBE = r"""
import json
import os
import pathlib
from ament_index_python.packages import get_package_prefix, get_package_share_directory

import iiwa_simulation
from iiwa_msgs.msg import SceneObject, SceneSnapshot, SimulationStatus
from iiwa_msgs.srv import (
    AttachObject,
    CheckCollision,
    ControlSimulation,
    CreateSceneObject,
    DeleteSceneObject,
    DetachObject,
    GetScene,
    GetSimulationStatus,
    UpdateSceneObject,
    ValidatePlan,
)

prefix = pathlib.Path(get_package_prefix("iiwa_simulation"))
share = pathlib.Path(get_package_share_directory("iiwa_simulation"))
module_file = pathlib.Path(iiwa_simulation.__file__)
executable = prefix / "lib" / "iiwa_simulation" / "iiwa_simulation"
print(json.dumps({
    "prefix": str(prefix),
    "share": str(share),
    "module_file": str(module_file),
    "executable": str(executable),
    "executable_exists": executable.is_file() and os.access(executable, os.X_OK),
    "types": [
        SceneObject.__name__,
        SceneSnapshot.__name__,
        SimulationStatus.__name__,
        AttachObject.__name__,
        CheckCollision.__name__,
        ControlSimulation.__name__,
        CreateSceneObject.__name__,
        DeleteSceneObject.__name__,
        DetachObject.__name__,
        GetScene.__name__,
        GetSimulationStatus.__name__,
        UpdateSceneObject.__name__,
        ValidatePlan.__name__,
    ],
}, ensure_ascii=False))
"""


def test_clean_install_prefix_contains_simulation_package(tmp_path_factory: pytest.TempPathFactory) -> None:
    """Пакет iiwa_simulation и типы iiwa_msgs устанавливаются в чистый префикс."""
    root = tmp_path_factory.mktemp("simulation_clean_install")
    ws = _colcon_build(root, ["iiwa_msgs", "iiwa_utils", "iiwa_simulation"], timeout=300)
    outputs = _belated_run_installed_python(ws, CLEAN_PREFIX_PROBE, timeout=60)
    data = json.loads(outputs.strip().splitlines()[-1])
    prefix = Path(data["prefix"]).resolve()
    install_root = ws.install.resolve()
    source_root = SRC.resolve()
    assert prefix.is_relative_to(install_root), f"Пакет установлен вне префикса: {prefix}"
    assert not prefix.is_relative_to(source_root)
    assert Path(data["share"]).resolve().is_relative_to(install_root)
    module_path = Path(data["module_file"]).resolve()
    assert module_path.is_relative_to(install_root), f"Модуль импортирован не из префикса: {module_path}"
    assert not module_path.is_relative_to(source_root)
    assert data["executable_exists"] is True, data
    assert len(data["types"]) == 13, data
    launch_text = (
        SRC / "iiwa_bringup" / "launch" / "supported" / "simulation_nodes.py"
    ).read_text(encoding="utf-8")
    assert "iiwa_simulation" in launch_text, "Launch симуляции не подключает узел iiwa_simulation"
    assert "gazebo_bridge" in launch_text and "ControlWorld" in launch_text, (
        "Launch симуляции не подключает мосты gazebo_bridge"
    )


def _belated_run_installed_python(ws: InstalledWorkspace, code: str, timeout: int = 60) -> str:
    """Выполняет Python в окружении установленного префикса и возвращает stdout."""
    script = (
        "set -e\n"
        "source /opt/ros/jazzy/setup.bash\n"
        f"source '{ws.install}/setup.bash'\n"
        "python3 - <<'PY'\n"
        f"{code}\n"
        "PY\n"
    )
    result = subprocess.run(
        ["bash", "--noprofile", "--norc", "-c", script],
        cwd=ws.workdir,
        env=_clean_env(ws.home),
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=timeout,
    )
    if result.returncode != 0:
        raise AssertionError(
            "Изолированный запуск Python завершился ошибкой.\n"
            f"stdout:\n{result.stdout}\nstderr:\n{result.stderr}"
        )
    return result.stdout


# ---------------------------------------------------------------------------
# 8. Повторный запуск и остановка без сирот
# ---------------------------------------------------------------------------


def test_repeated_start_and_stop_leaves_no_orphans(
    installed_workspace: InstalledWorkspace,
    tmp_path: Path,
) -> None:
    """Повторный запуск и штатная остановка не оставляют сиротских процессов."""
    setting = _write_setting(installed_workspace, tmp_path / "restart_setting.yaml")
    for iteration in (1, 2):
        session = LaunchSession(
            installed_workspace,
            setting,
            timeout=30.0,
            log_path=tmp_path / f"restart_{iteration}.log",
        )
        try:
            session.wait_for_ready(timeout=35.0)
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
