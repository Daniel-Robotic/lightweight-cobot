"""Контрактные тесты этапа 06: две камеры Intel RealSense D455.

Проверяются три сценария спецификации rgbd-cameras на реальном Gazebo
Harmonic в изолированных ROS_DOMAIN_ID и GZ_PARTITION, с явно снятым
DISPLAY (headless-рендер без X11):
- «Два ракурса»: одновременные RGB, глубина, CameraInfo, TF и облака точек
  обеих камер; изменение конфигурации руки меняет позу d455_hand, а
  d455_top остаётся неподвижной и видит стол; частоты измеряются по
  симуляционным меткам времени (верхняя RGB ~30 Гц, глубина ~15 Гц).
- «Метрика»: плоская мишень перпендикулярна оптической оси на 1 м и без
  шума даёт центральную глубину 1±0.01 м; известная 3D-точка проецируется
  через CameraInfo и оптический кадр с ошибкой не более 1 пикселя;
  отсутствующие/далёкие точки — NaN в 32FC1 и PointCloud2.
- «Экономия ресурсов»: у верхней отключено облако точек, ручная камера
  выключена; верхняя отдаёт свежие RGB и глубину, отключённые потоки не
  публикуются и не выдают старые кадры как новые; переключатели работают
  независимо через сервис управления.

Дополнительно проверяются установка и валидация профилей в чистом
временном префиксе, отсутствие Webots-формата в профилях и повторный
запуск/остановка без осиротевших процессов.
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
READY_MARKER = "Готовность симуляции Gazebo подтверждена"
CYRILLIC = re.compile(r"[А-Яа-яЁё]")
TOP_ID = "d455_top"
HAND_ID = "d455_hand"
TOP_FRAME = "d455_top_optical_frame"
HAND_FRAME = "camera_optical_frame"

TOP_PROFILE = "pkg://iiwa_config/config/cameras/d455_top.yaml"
HAND_PROFILE = "pkg://iiwa_config/config/cameras/d455_hand.yaml"


def _assert_top_optical_orientation(quaternion) -> None:
    """Проверяет кадр верхней D455: ось +Z вниз, +X → −Y, +Y → −X."""
    x, y, z, w = (float(v) for v in quaternion)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    assert norm > 1e-9, f"Нулевой кватернион ориентации d455_top: {quaternion}"
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    axes = (
        (
            "optical +X",
            (
                1.0 - 2.0 * (y * y + z * z),
                2.0 * (x * y + z * w),
                2.0 * (x * z - y * w),
            ),
            (0.0, -1.0, 0.0),
        ),
        (
            "optical +Y",
            (
                2.0 * (x * y - z * w),
                1.0 - 2.0 * (x * x + z * z),
                2.0 * (y * z + x * w),
            ),
            (-1.0, 0.0, 0.0),
        ),
        (
            "optical +Z",
            (
                2.0 * (x * z + y * w),
                2.0 * (y * z - x * w),
                1.0 - 2.0 * (x * x + y * y),
            ),
            (0.0, 0.0, -1.0),
        ),
    )
    for label, actual, expected in axes:
        error = max(abs(a - e) for a, e in zip(actual, expected))
        assert error <= 1e-5, (
            f"Ориентация d455_top: ось {label} направлена в {actual}, "
            f"ожидалось {expected} (ошибка {error})"
        )

PACKAGES = [
    "iiwa_msgs",
    "iiwa_config",
    "iiwa_description",
    "iiwa_utils",
    "iiwa_planning",
    "iiwa_web",
    "iiwa_simulation",
    "iiwa_scene",
    "iiwa_bringup",
]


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
    """Минимальное окружение без унаследованных путей и без DISPLAY."""
    env = {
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
    env.pop("DISPLAY", None)
    return env


@pytest.fixture(scope="session")
def installed_workspace(tmp_path_factory: pytest.TempPathFactory) -> InstalledWorkspace:
    """Собирает выбранные пакеты colcon в чистый временный префикс."""
    root = tmp_path_factory.mktemp("rgbd_cameras_ws")
    build = root / "build"
    install = root / "install"
    log = root / "log"
    workdir = root / "workdir"
    home = root / "home"
    workdir.mkdir()
    home.mkdir()

    env = _clean_env(home)
    env["HOME"] = os.environ.get("HOME", "/home/daniel")
    env["COLCON_DEFAULTS_FILE"] = str(REPO / "colcon_defaults.yaml")
    command = (
        "set -e\n"
        "source /opt/ros/jazzy/setup.bash\n"
        f"colcon --log-base '{log}' build "
        f"--packages-select {' '.join(PACKAGES)} "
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
        timeout=480,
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


def _installed_setting(ws: InstalledWorkspace) -> Path:
    path = ws.install / "iiwa_config" / "share" / "iiwa_config" / "config" / "setting.yaml"
    assert path.is_file(), f"В установленном share нет профиля настроек: {path}"
    return path


def _write_setting(
    ws: InstalledWorkspace,
    target: Path,
    cameras: list[dict],
    *,
    world: str | None = None,
    description: str | None = None,
    robot_position: str | None = None,
) -> Path:
    """Создаёт корневой файл настроек с заданным списком камер и миром."""
    data = yaml.safe_load(_installed_setting(ws).read_text(encoding="utf-8"))
    data.pop("profile", None)
    data["foxglove"]["enabled"] = False
    data["web"]["enabled"] = False
    data["digital_twin"]["gazebo"]["cameras"] = cameras
    if world is not None:
        data["digital_twin"]["gazebo"]["world"] = world
    if description is not None:
        data["robot"]["description"] = str(description)
    if robot_position is not None:
        data["digital_twin"]["gazebo"]["pose"] = {
            "position": robot_position,
            "orientation": "0 0 1 0",
        }
    target.write_text(yaml.safe_dump(data, allow_unicode=True), encoding="utf-8")
    return target


def _session_env(ws: InstalledWorkspace) -> tuple[dict[str, str], str, str]:
    """Окружение изолированной сессии без DISPLAY."""
    suffix = uuid.uuid4().hex[:10]
    domain = str(200 + (uuid.uuid4().int % 30))
    partition = f"iiwa7_stage06_{suffix}"
    env = _clean_env(ws.home)
    env.update({
        "ROS_DOMAIN_ID": domain,
        "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
        "GZ_PARTITION": partition,
    })
    assert "DISPLAY" not in env, "Тесты этапа 06 должны явно снимать DISPLAY"
    return env, domain, partition


def _bash(ws: InstalledWorkspace, env: dict[str, str], script: str, timeout: int = 40):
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


class LaunchSession:
    """Запущенный `ros2 launch` симуляции с камерами в отдельной группе процессов."""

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
        assert "DISPLAY" not in self.env
        command = (
            "set -e\n"
            "unset DISPLAY\n"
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

    def wait_for_ready(self, timeout: float = 50.0) -> str:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            text = self.log_text()
            if READY_MARKER in text:
                return text
            if self.proc.poll() is not None:
                raise AssertionError(
                    "Запуск симуляции с камерами завершился до готовности.\n"
                    f"Код возврата: {self.proc.returncode}\nЖурнал:\n{text}"
                )
            time.sleep(0.2)
        raise AssertionError(
            "Симуляция с камерами не подтвердила готовность за отведённое время.\n"
            f"Журнал:\n{self.log_text()}"
        )

    def stop(self, timeout: float = 8.0) -> bool:
        """Останавливает группу процессов; True — штатная остановка по SIGINT."""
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
# Общий фрагмент зонда: геометрия TF и подписки на топики камер
# ---------------------------------------------------------------------------

COMMON_PROBE_HEADER = r"""
import json
import math
import time
from dataclasses import dataclass

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, JointState, PointCloud2
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage


def stamp_sec(header):
    return float(header.stamp.sec) + float(header.stamp.nanosec) * 1e-9


def quat_to_rot(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=float)


def transform_matrix(translation, rotation):
    mat = np.eye(4)
    mat[:3, :3] = quat_to_rot(rotation)
    mat[:3, 3] = translation
    return mat


def pose_from_transform(transform):
    t = transform.transform.translation
    r = transform.transform.rotation
    return (
        [float(t.x), float(t.y), float(t.z)],
        [float(r.x), float(r.y), float(r.z), float(r.w)],
    )


def chain_pose(transforms, child, root, timeout_note="TF"):
    if child not in transforms:
        raise RuntimeError(f"Нет кадра {child} ({timeout_note}); есть: {sorted(transforms)}")
    mat = np.eye(4)
    current = child
    visited = set()
    while current != root:
        if current in visited:
            raise RuntimeError(f"Цикл TF вокруг {current}")
        visited.add(current)
        entry = transforms.get(current)
        if entry is None:
            raise RuntimeError(
                f"Не найден родитель кадра {current} до {root}; есть: {sorted(transforms)}"
            )
        parent, translation, rotation = entry
        mat = transform_matrix(translation, rotation) @ mat
        current = parent
    t = mat[:3, 3]
    r = mat[:3, :3]
    q = rotation_matrix_to_quat(r)
    return [float(t[0]), float(t[1]), float(t[2])], q


def rotation_matrix_to_quat(r):
    trace = float(r[0, 0] + r[1, 1] + r[2, 2])
    if trace > 0:
        s = math.sqrt(trace + 1.0) * 2
        w = 0.25 * s
        x = (r[2, 1] - r[1, 2]) / s
        y = (r[0, 2] - r[2, 0]) / s
        z = (r[1, 0] - r[0, 1]) / s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2
        w = (r[2, 1] - r[1, 2]) / s
        x = 0.25 * s
        y = (r[0, 1] + r[1, 0]) / s
        z = (r[0, 2] + r[2, 0]) / s
    elif r[1, 1] > r[2, 2]:
        s = math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2
        w = (r[0, 2] - r[2, 0]) / s
        x = (r[0, 1] + r[1, 0]) / s
        y = 0.25 * s
        z = (r[1, 2] + r[2, 1]) / s
    else:
        s = math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2
        w = (r[1, 0] - r[0, 1]) / s
        x = (r[0, 2] + r[2, 0]) / s
        y = (r[1, 2] + r[2, 1]) / s
        z = 0.25 * s
    q = np.array([x, y, z, w], dtype=float)
    norm = float(np.linalg.norm(q))
    return [float(v / norm) for v in q]


class ProbeNode(Node):
    def __init__(self):
        super().__init__("rgbd_stage06_probe")

    def add_topic_cb(self, msg_type, topic, cb):
        qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        return self.create_subscription(msg_type, topic, cb, qos)
"""


# ---------------------------------------------------------------------------
# Сценарий 1: «Два ракурса»
# ---------------------------------------------------------------------------

TWO_VIEWS_PROBE = COMMON_PROBE_HEADER + r"""
TOPIC_TOP = "/cameras/d455_top"
TOPIC_HAND = "/cameras/d455_hand"
TOP_ID = "d455_top"
HAND_ID = "d455_hand"
IDS = ("d455_top", "d455_hand")
TARGET = [0.30, -0.20, 0.25, -0.15, 0.20, -0.10, 0.23]
JOINT_NAMES = [f"joint{i}" for i in range(1, 8)]

rclpy.init()
node = ProbeNode()
state = {
    "stamps": {f"{cid}/{kind}": [] for cid in IDS for kind in ("rgb", "depth", "info", "points")},
    "counts": {f"{cid}/{kind}": 0 for cid in IDS for kind in ("rgb", "depth", "info", "points")},
    "image_meta": {},
    "last_frame": {},
    "first_pixels": {},
    "last_pixels": {},
    "ci": {},
    "points_meta": {},
    "transforms": {},
    "joints": None,
    "clock": [],
    "errors": [],
}


def on_tf(msg):
    for tr in msg.transforms:
        parent = tr.header.frame_id
        child = tr.child_frame_id
        t, q = pose_from_transform(tr)
        state["transforms"][child] = (parent, t, q)


def on_clock(msg):
    state["clock"].append(float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9)


def on_joints(msg):
    state["joints"] = {
        "names": list(msg.name),
        "positions": [float(v) for v in msg.position],
    }


def make_image_cb(cid, kind):
    key = f"{cid}/{kind}"

    def cb(msg):
        state["counts"][key] += 1
        s = stamp_sec(msg.header)
        stamps = state["stamps"][key]
        if not stamps or abs(s - stamps[-1]) > 1e-9:
            stamps.append(s)
        meta = {
            "width": int(msg.width),
            "height": int(msg.height),
            "encoding": str(msg.encoding),
            "step": int(msg.step),
            "is_bigendian": int(msg.is_bigendian),
            "frame_id": str(msg.header.frame_id),
            "data_len": len(msg.data),
            "stamp": s,
        }
        state["image_meta"][key] = meta
        raw = bytes(msg.data)
        if kind == "rgb":
            arr = np.frombuffer(raw, dtype=np.uint8)
            stats = {
                "mean": float(arr.mean()) if arr.size else 0.0,
                "std": float(arr.std()) if arr.size else 0.0,
                "sha1": __import__("hashlib").sha1(raw).hexdigest(),
            }
            if cid == TOP_ID and arr.size == int(msg.height) * int(msg.width) * 3:
                pixels = arr.reshape(int(msg.height), int(msg.width), 3)
                if str(msg.encoding) == "bgr8":
                    pixels = pixels[:, :, ::-1]
                r = pixels[:, :, 0].astype(np.int32)
                g = pixels[:, :, 1].astype(np.int32)
                b = pixels[:, :, 2].astype(np.int32)
                # Оранжевые акценты звеньев приходят из материалов COLLADA;
                # единый бежевый URDF-материал их бы затирал.
                stats["orange_pixels"] = int(
                    ((r > 100) & ((r - b) > 40) & ((r - g) > 15)).sum()
                )
        else:
            arr = np.frombuffer(raw, dtype="<f4") if len(raw) % 4 == 0 else np.array([], dtype="<f4")
            finite = arr[np.isfinite(arr)]
            stats = {
                "finite_count": int(finite.size),
                "nan_count": int(np.isnan(arr).sum()),
                "inf_count": int(np.isinf(arr).sum()),
                "min": float(finite.min()) if finite.size else 0.0,
                "max": float(finite.max()) if finite.size else 0.0,
                "median": float(np.median(finite)) if finite.size else 0.0,
                "sha1": __import__("hashlib").sha1(raw).hexdigest(),
            }
        if key not in state["first_pixels"]:
            state["first_pixels"][key] = stats
        state["last_pixels"][key] = stats

    return cb


def make_info_cb(cid):
    key = f"{cid}/info"

    def cb(msg):
        state["counts"][key] += 1
        s = stamp_sec(msg.header)
        stamps = state["stamps"][key]
        if not stamps or abs(s - stamps[-1]) > 1e-9:
            stamps.append(s)
        state["ci"][cid] = {
            "width": int(msg.width),
            "height": int(msg.height),
            "frame_id": str(msg.header.frame_id),
            "distortion_model": str(msg.distortion_model),
            "d": [float(v) for v in msg.d],
            "k": [float(v) for v in msg.k],
            "r": [float(v) for v in msg.r],
            "p": [float(v) for v in msg.p],
            "stamp": s,
        }

    return cb


def make_points_cb(cid):
    key = f"{cid}/points"

    def cb(msg):
        state["counts"][key] += 1
        s = stamp_sec(msg.header)
        stamps = state["stamps"][key]
        if not stamps or abs(s - stamps[-1]) > 1e-9:
            stamps.append(s)
        fields = [(str(f.name), int(f.offset), int(f.datatype), int(f.count)) for f in msg.fields]
        raw = bytes(msg.data)
        previous_meta = state["points_meta"].get(key)
        sample = previous_meta.get("sample", {}) if previous_meta else {}
        if not sample and len(raw) >= 12 and msg.point_step >= 12:
            step = int(msg.point_step)
            count = len(raw) // step
            if count > 0:
                dtype = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rest", f"V{step - 12}")])
                arr = np.frombuffer(raw[: count * step], dtype=dtype)
                finite = np.isfinite(arr["x"]) & np.isfinite(arr["y"]) & np.isfinite(arr["z"])
                sample = {
                    "point_count": int(count),
                    "finite_count": int(finite.sum()),
                    "nan_count": int((~finite).sum()),
                    "x_range": [float(np.nanmin(arr["x"])) if finite.any() else 0.0,
                                float(np.nanmax(arr["x"])) if finite.any() else 0.0],
                    "z_range": [float(np.nanmin(arr["z"])) if finite.any() else 0.0,
                                float(np.nanmax(arr["z"])) if finite.any() else 0.0],
                }
        state["points_meta"][key] = {
            "width": int(msg.width),
            "height": int(msg.height),
            "point_step": int(msg.point_step),
            "row_step": int(msg.row_step),
            "is_dense": bool(msg.is_dense),
            "is_bigendian": bool(msg.is_bigendian),
            "frame_id": str(msg.header.frame_id),
            "fields": fields,
            "data_len": len(raw),
            "stamp": s,
            "sample": sample,
        }

    return cb


rclpy_ok = True
try:
    for cid, prefix in ((TOP_ID, TOPIC_TOP), (HAND_ID, TOPIC_HAND)):
        node.add_topic_cb(Image, f"{prefix}/rgb", make_image_cb(cid, "rgb"))
        node.add_topic_cb(Image, f"{prefix}/depth", make_image_cb(cid, "depth"))
        node.add_topic_cb(CameraInfo, f"{prefix}/camera_info", make_info_cb(cid))
        node.add_topic_cb(PointCloud2, f"{prefix}/points", make_points_cb(cid))
    tf_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
    tf_static_qos = QoSProfile(
        depth=20,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    node.create_subscription(TFMessage, "/tf", on_tf, tf_qos)
    node.create_subscription(TFMessage, "/tf_static", on_tf, tf_static_qos)
    node.create_subscription(JointState, "/joint_states", on_joints, tf_qos)
    node.create_subscription(Clock, "/clock", on_clock, tf_qos)

    def spin_for(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.02)

    def has_min_frames():
        for cid in IDS:
            for kind in ("rgb", "depth", "info", "points"):
                if state["counts"][f"{cid}/{kind}"] < 2:
                    return False
        return bool(state["transforms"]) and state["joints"] is not None and len(state["clock"]) >= 2

    deadline = time.monotonic() + 18.0
    while time.monotonic() < deadline and not has_min_frames():
        rclpy.spin_once(node, timeout_sec=0.05)

    # Измеряем частоты по симуляционным меткам на окне не менее 1.5 с sim-time.
    clear_keys = {
        f"{cid}/{kind}": []
        for cid in IDS
        for kind in ("rgb", "depth", "info", "points")
    }
    for key in clear_keys:
        state["stamps"][key].clear()
    clock_start = state["clock"][-1] if state["clock"] else 0.0
    deadline = time.monotonic() + 25.0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.03)
        sim_now = state["clock"][-1] if state["clock"] else clock_start
        if sim_now - clock_start >= 1.5:
            break

    rates = {}
    for key, stamps in state["stamps"].items():
        unique = sorted({round(s, 6) for s in stamps})
        if len(unique) >= 2 and unique[-1] > unique[0]:
            rate = (len(unique) - 1) / (unique[-1] - unique[0])
        else:
            rate = 0.0
        rates[key] = {
            "count": len(unique),
            "first": unique[0] if unique else 0.0,
            "last": unique[-1] if unique else 0.0,
            "rate": rate,
        }

    initial_tf = {}
    for child in ("camera_hand", "camera_optical_frame", "d455_top_optical_frame"):
        if child in state["transforms"]:
            initial_tf[child] = state["transforms"][child]
    hand_initial_pose = chain_pose(state["transforms"], "camera_optical_frame", "base_link", "начальный TF")
    top_initial_pose = chain_pose(state["transforms"], "d455_top_optical_frame", "world", "начальный TF")

    initial_hand_stats = dict(state["last_pixels"].get("d455_hand/rgb", {}))
    initial_hand_depth = dict(state["last_pixels"].get("d455_hand/depth", {}))
    top_initial_rgb = dict(state["last_pixels"].get("d455_top/rgb", {}))
    top_initial_depth = dict(state["last_pixels"].get("d455_top/depth", {}))

    # Двигаем руку реальной целью FollowJointTrajectory и ждём новые кадры.
    from rclpy.action import ActionClient
    from control_msgs.action import FollowJointTrajectory
    from trajectory_msgs.msg import JointTrajectoryPoint

    action = ActionClient(node, FollowJointTrajectory, "/iiwa_arm_controller/follow_joint_trajectory")
    action_ready = action.wait_for_server(timeout_sec=12.0)
    action_result = {"accepted": False, "done": False}
    if action_ready:
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINT_NAMES
        point = JointTrajectoryPoint()
        point.positions = TARGET
        point.velocities = [0.0] * 7
        point.accelerations = [0.0] * 7
        point.time_from_start.sec = 2
        point.time_from_start.nanosec = 0
        goal.trajectory.points = [point]
        send_future = action.send_goal_async(goal)
        deadline = time.monotonic() + 12.0
        while not send_future.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        if send_future.done() and send_future.result() is not None:
            handle = send_future.result()
            action_result["accepted"] = bool(handle.accepted)
            if handle.accepted:
                result_future = handle.get_result_async()
                deadline = time.monotonic() + 40.0
                while not result_future.done() and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.05)
                action_result["done"] = result_future.done()
                if result_future.done() and result_future.result() is not None:
                    action_result["error_code"] = int(result_future.result().result.error_code)
    # Даём RSP и камерам выдать кадры после завершения движения.
    clock_after_action = state["clock"][-1] if state["clock"] else 0.0
    deadline = time.monotonic() + 12.0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.03)
        sim_now = state["clock"][-1] if state["clock"] else clock_after_action
        if sim_now - clock_after_action >= 0.8:
            break
    hand_final_pose = chain_pose(state["transforms"], "camera_optical_frame", "base_link", "конечный TF")
    top_final_pose = chain_pose(state["transforms"], "d455_top_optical_frame", "world", "конечный TF")

    result = {
        "counts": state["counts"],
        "image_meta": state["image_meta"],
        "first_pixels": state["first_pixels"],
        "last_pixels": state["last_pixels"],
        "rates": rates,
        "ci": state["ci"],
        "points_meta": state["points_meta"],
        "transforms": {k: [v[0], v[1], v[2]] for k, v in state["transforms"].items()},
        "initial_tf": initial_tf,
        "hand_initial_pose": hand_initial_pose,
        "hand_final_pose": hand_final_pose,
        "top_initial_pose": top_initial_pose,
        "top_final_pose": top_final_pose,
        "initial_hand_rgb": initial_hand_stats,
        "initial_hand_depth": initial_hand_depth,
        "top_initial_rgb": top_initial_rgb,
        "top_initial_depth": top_initial_depth,
        "final_hand_rgb": state["last_pixels"].get("d455_hand/rgb", {}),
        "final_hand_depth": state["last_pixels"].get("d455_hand/depth", {}),
        "joints": state["joints"],
        "clock_range": [min(state["clock"]), max(state["clock"])] if state["clock"] else [],
        "action": action_result,
    }
finally:
    node.destroy_node()
    rclpy.shutdown()

print(json.dumps(result, ensure_ascii=False))
"""


# ---------------------------------------------------------------------------
# Сценарий 2: «Метрика»
# ---------------------------------------------------------------------------

METRIC_PROBE = COMMON_PROBE_HEADER + r"""
PREFIX = "/cameras/d455_top"
TARGET_POINT = [-0.15, -0.08, 1.49]

rclpy.init()
node = ProbeNode()
frames = {"rgb": {}, "depth": {}, "info": {}, "points": {}}
counts = {"rgb": 0, "depth": 0, "info": 0, "points": 0}
transforms = {}
clock = []


def on_tf(msg):
    for tr in msg.transforms:
        t, q = pose_from_transform(tr)
        transforms[tr.child_frame_id] = (tr.header.frame_id, t, q)


def on_clock(msg):
    clock.append(float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9)


def on_rgb(msg):
    counts["rgb"] += 1
    s = round(stamp_sec(msg.header), 6)
    frames["rgb"][s] = {
        "width": int(msg.width), "height": int(msg.height), "encoding": msg.encoding,
        "step": int(msg.step), "frame_id": msg.header.frame_id,
        "data": bytes(msg.data),
    }
    # Храним несколько последних кадров для сопоставления по метке.
    for key in sorted(frames["rgb"])[:-6]:
        frames["rgb"].pop(key, None)


def on_depth(msg):
    counts["depth"] += 1
    s = round(stamp_sec(msg.header), 6)
    frames["depth"][s] = {
        "width": int(msg.width), "height": int(msg.height), "encoding": msg.encoding,
        "step": int(msg.step), "frame_id": msg.header.frame_id,
        "data": bytes(msg.data),
    }
    for key in sorted(frames["depth"])[:-6]:
        frames["depth"].pop(key, None)


def on_info(msg):
    counts["info"] += 1
    s = round(stamp_sec(msg.header), 6)
    frames["info"][s] = {
        "width": int(msg.width), "height": int(msg.height),
        "frame_id": str(msg.header.frame_id),
        "k": [float(v) for v in msg.k],
        "p": [float(v) for v in msg.p],
        "r": [float(v) for v in msg.r],
        "d": [float(v) for v in msg.d],
        "distortion_model": str(msg.distortion_model),
    }
    for key in sorted(frames["info"])[:-6]:
        frames["info"].pop(key, None)


def on_points(msg):
    counts["points"] += 1
    s = round(stamp_sec(msg.header), 6)
    frames["points"][s] = {
        "width": int(msg.width), "height": int(msg.height),
        "point_step": int(msg.point_step), "row_step": int(msg.row_step),
        "frame_id": str(msg.header.frame_id),
        "fields": [(str(f.name), int(f.offset), int(f.datatype), int(f.count)) for f in msg.fields],
        "data": bytes(msg.data),
    }
    for key in sorted(frames["points"])[:-6]:
        frames["points"].pop(key, None)


rclpy_ok = True
try:
    node.add_topic_cb(Image, f"{PREFIX}/rgb", on_rgb)
    node.add_topic_cb(Image, f"{PREFIX}/depth", on_depth)
    node.add_topic_cb(CameraInfo, f"{PREFIX}/camera_info", on_info)
    node.add_topic_cb(PointCloud2, f"{PREFIX}/points", on_points)
    tf_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
    tf_static_qos = QoSProfile(
        depth=20,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    node.create_subscription(TFMessage, "/tf_static", on_tf, tf_static_qos)
    node.create_subscription(TFMessage, "/tf", on_tf, tf_qos)
    node.create_subscription(Clock, "/clock", on_clock, tf_qos)

    deadline = time.monotonic() + 18.0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if (
            counts["rgb"] >= 8
            and counts["depth"] >= 4
            and counts["info"] >= 4
            and counts["points"] >= 4
            and "d455_top_optical_frame" in transforms
            and len(clock) >= 2
        ):
            break
    # Накапливаем ещё немного кадров, чтобы использовать свежий кадр.
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.03)

    assert frames["depth"], "Нет кадров глубины"
    assert frames["rgb"], "Нет RGB-кадров"
    assert frames["info"], "Нет CameraInfo"
    assert frames["points"], "Нет облаков точек"

    # Берём свежий общий кадр: одна и та же симуляционная метка во всех потоках.
    common = []
    deadline = time.monotonic() + 4.0
    while time.monotonic() < deadline:
        common = sorted(
            set(frames["rgb"]) & set(frames["depth"]) & set(frames["info"]) & set(frames["points"])
        )
        if common:
            break
        rclpy.spin_once(node, timeout_sec=0.03)
    assert common, (
        "Нет общего кадра RGB/depth/CameraInfo/points по симуляционной метке: "
        f"rgb={sorted(frames['rgb'])}, depth={sorted(frames['depth'])}, "
        f"info={sorted(frames['info'])}, points={sorted(frames['points'])}"
    )
    common_s = common[-1]
    depth_s = rgb_s = info_s = points_s = common_s
    depth = frames["depth"][depth_s]
    info = frames["info"][info_s]
    rgb = frames["rgb"][rgb_s]
    points = frames["points"][points_s]

    d_arr = np.frombuffer(depth["data"], dtype="<f4").reshape(depth["height"], depth["width"])
    center = d_arr[238:243, 318:323]
    finite = d_arr[np.isfinite(d_arr)]
    center_finite = center[np.isfinite(center)]

    rgb_arr = np.frombuffer(rgb["data"], dtype=np.uint8).reshape(rgb["height"], rgb["width"], 3).astype(float)
    red_mask = (
        (rgb_arr[:, :, 0] > 120.0)
        & (rgb_arr[:, :, 0] > rgb_arr[:, :, 1] * 1.6 + 10.0)
        & (rgb_arr[:, :, 0] > rgb_arr[:, :, 2] * 1.6 + 10.0)
    )
    ys, xs = np.nonzero(red_mask)
    centroid = None
    expected_pixel = None
    projection_error = None
    world_to_opt = None
    if "d455_top_optical_frame" in transforms:
        parent, translation, rotation = transforms["d455_top_optical_frame"]
        if parent == "world":
            world_to_opt = transform_matrix(translation, rotation)
    if xs.size and world_to_opt is not None:
        # Центр пикселя (i, j) в непрерывных координатах кадра — (i + 0.5, j + 0.5).
        centroid = [float(xs.mean()) + 0.5, float(ys.mean()) + 0.5]
        inv = np.linalg.inv(world_to_opt)
        p_world = np.array(TARGET_POINT + [1.0], dtype=float)
        p_opt = inv @ p_world
        fx, fy = float(info["k"][0]), float(info["k"][4])
        cx, cy = float(info["k"][2]), float(info["k"][5])
        u = fx * p_opt[0] / p_opt[2] + cx
        v = fy * p_opt[1] / p_opt[2] + cy
        expected_pixel = [float(u), float(v)]
        projection_error = math.hypot(centroid[0] - u, centroid[1] - v)

    # Проверяем облако точек: центральная точка ~ (0,0,1), невалидные — NaN.
    p_arr = None
    if len(points["data"]) == points["height"] * points["row_step"] and points["point_step"] >= 12:
        dtype = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rest", f"V{points['point_step'] - 12}")])
        p_arr = np.frombuffer(points["data"], dtype=dtype).reshape(points["height"], points["width"])
    out = {
        "counts": counts,
        "depth_stamp": depth_s,
        "rgb_stamp": rgb_s,
        "info_stamp": info_s,
        "points_stamp": points_s,
        "stamps_aligned": depth_s == rgb_s == info_s == points_s,
        "depth_encoding": depth["encoding"],
        "depth_frame": depth["frame_id"],
        "depth_width": depth["width"],
        "depth_height": depth["height"],
        "depth_step": depth["step"],
        "depth_data_len": len(depth["data"]),
        "center_mean": float(center_finite.mean()) if center_finite.size else None,
        "center_min": float(center_finite.min()) if center_finite.size else None,
        "center_max": float(center_finite.max()) if center_finite.size else None,
        "depth_finite": int(finite.size),
        "depth_nan": int(np.isnan(d_arr).sum()),
        "depth_inf": int(np.isinf(d_arr).sum()),
        "depth_zero": int((d_arr == 0.0).sum()),
        "depth_min": float(finite.min()) if finite.size else None,
        "depth_max": float(finite.max()) if finite.size else None,
        "rgb_encoding": rgb["encoding"],
        "rgb_frame": rgb["frame_id"],
        "rgb_width": rgb["width"],
        "rgb_height": rgb["height"],
        "rgb_data_len": len(rgb["data"]),
        "info": info,
        "transforms": {k: [v[0], v[1], v[2]] for k, v in transforms.items()},
        "red_pixels": int(xs.size),
        "red_centroid": centroid,
        "expected_pixel": expected_pixel,
        "projection_error": projection_error,
        "points_frame": points["frame_id"],
        "points_width": points["width"],
        "points_height": points["height"],
        "points_step": points["point_step"],
        "points_row_step": points["row_step"],
        "points_data_len": len(points["data"]),
        "points_fields": points["fields"],
        "points_nan": int((~np.isfinite(p_arr["x"]) | ~np.isfinite(p_arr["y"]) | ~np.isfinite(p_arr["z"])).sum()) if p_arr is not None else None,
        "points_center": (
            [float(p_arr[240, 320]["x"]), float(p_arr[240, 320]["y"]), float(p_arr[240, 320]["z"])]
            if p_arr is not None else None
        ),
        "points_corner": (
            [float(p_arr[0, 0]["x"]), float(p_arr[0, 0]["y"]), float(p_arr[0, 0]["z"])]
            if p_arr is not None else None
        ),
        "clock_range": [min(clock), max(clock)] if clock else [],
    }
finally:
    node.destroy_node()
    rclpy.shutdown()

print(json.dumps(out, ensure_ascii=False))
"""


# ---------------------------------------------------------------------------
# Сценарий 3: «Экономия ресурсов» и независимые переключатели
# ---------------------------------------------------------------------------

ECONOMY_PROBE = COMMON_PROBE_HEADER + r"""
from iiwa_msgs.srv import ControlCamera

TOP = "/cameras/d455_top"
HAND = "/cameras/d455_hand"
state = {
    "counts": {},
    "stamps": {},
    "hand_topics_seen": [],
    "service": [],
    "clock": [],
}


def bump(key, stamp=None):
    state["counts"][key] = state["counts"].get(key, 0) + 1
    if stamp is not None:
        state["stamps"].setdefault(key, []).append(stamp)


rclpy.init()
node = ProbeNode()


def make_img_cb(key):
    def cb(msg):
        bump(key, float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9)
    return cb


def make_info_cb(key):
    def cb(msg):
        bump(key, float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9)
    return cb


def make_points_cb(key):
    def cb(msg):
        bump(key, float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9)
    return cb


def on_clock(msg):
    state["clock"].append(float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9)


def spin_for(seconds):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)


def spin_sim(sim_seconds, timeout=8.0):
    start_sim = state["clock"][-1] if state["clock"] else 0.0
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
        now_sim = state["clock"][-1] if state["clock"] else 0.0
        if now_sim - start_sim >= sim_seconds:
            return now_sim - start_sim
    return (state["clock"][-1] if state["clock"] else 0.0) - start_sim


def call_control(camera_id, operation):
    client = node.create_client(ControlCamera, "/cameras/control")
    if not client.wait_for_service(timeout_sec=5.0):
        return {"success": False, "code": "SERVICE_UNAVAILABLE", "message": "нет сервиса"}
    req = ControlCamera.Request()
    req.id = camera_id
    req.operation = operation
    future = client.call_async(req)
    deadline = time.monotonic() + 5.0
    while not future.done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    if not future.done() or future.result() is None:
        return {"success": False, "code": "NO_RESPONSE", "message": "нет ответа"}
    resp = future.result()
    return {
        "success": bool(resp.success),
        "code": str(resp.code),
        "message": str(resp.message),
        "enabled": bool(resp.enabled),
        "points_enabled": bool(resp.points_enabled),
    }


try:
    node.add_topic_cb(Image, f"{TOP}/rgb", make_img_cb("top_rgb"))
    node.add_topic_cb(Image, f"{TOP}/depth", make_img_cb("top_depth"))
    node.add_topic_cb(CameraInfo, f"{TOP}/camera_info", make_info_cb("top_info"))
    node.add_topic_cb(PointCloud2, f"{TOP}/points", make_points_cb("top_points"))
    node.add_topic_cb(Image, f"{HAND}/rgb", make_img_cb("hand_rgb"))
    node.add_topic_cb(Image, f"{HAND}/depth", make_img_cb("hand_depth"))
    node.add_topic_cb(CameraInfo, f"{HAND}/camera_info", make_info_cb("hand_info"))
    node.add_topic_cb(PointCloud2, f"{HAND}/points", make_points_cb("hand_points"))
    node.create_subscription(Clock, "/clock", on_clock, QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT))

    spin_sim(2.0, timeout=12.0)
    initial = {
        "counts": dict(state["counts"]),
        "topic_names": sorted(
            name for name, _types in node.get_topic_names_and_types()
            if node.count_publishers(name) > 0
        ),
        "top_last_stamp": max(state["stamps"].get("top_rgb", [0.0]))
        if state["stamps"].get("top_rgb") else None,
        "top_depth_last_stamp": max(state["stamps"].get("top_depth", [0.0]))
        if state["stamps"].get("top_depth") else None,
    }

    before_enable_points = dict(state["counts"])
    svc_enable_points = call_control("d455_top", "enable_points")
    spin_sim(1.0, timeout=8.0)
    after_enable_points = {
        "counts": dict(state["counts"]),
        "top_points_stamps": list(state["stamps"].get("top_points", [])),
    }

    svc_disable_points = call_control("d455_top", "disable_points")
    counts_at_disable_points = dict(state["counts"])
    top_points_stamp_cut = max(state["stamps"].get("top_points", [0.0])) if state["stamps"].get("top_points") else 0.0
    spin_sim(1.0, timeout=8.0)
    after_disable_points = dict(state["counts"])

    svc_disable_camera = call_control("d455_top", "disable")
    counts_at_disable_camera = dict(state["counts"])
    stamps_at_disable_camera = {
        "rgb": max(state["stamps"].get("top_rgb", [0.0])) if state["stamps"].get("top_rgb") else 0.0,
        "depth": max(state["stamps"].get("top_depth", [0.0])) if state["stamps"].get("top_depth") else 0.0,
    }
    spin_sim(1.0, timeout=8.0)
    after_disable_camera = dict(state["counts"])

    svc_enable_camera = call_control("d455_top", "enable")
    spin_sim(1.0, timeout=8.0)
    after_enable_camera = {
        "counts": dict(state["counts"]),
        "rgb_stamps": list(state["stamps"].get("top_rgb", [])),
        "depth_stamps": list(state["stamps"].get("top_depth", [])),
    }

    svc_status = call_control("d455_top", "status")
    svc_hand = call_control("d455_hand", "enable")
    svc_bad_op = call_control("d455_top", "unknown_op")

    # Опрашиваем граф после всех переключений (только топики с публикаторами).
    topic_names = sorted(
        name for name, _types in node.get_topic_names_and_types()
        if node.count_publishers(name) > 0
    )
    out = {
        "initial": initial,
        "before_enable_points": before_enable_points,
        "svc_enable_points": svc_enable_points,
        "after_enable_points": after_enable_points,
        "svc_disable_points": svc_disable_points,
        "counts_at_disable_points": counts_at_disable_points,
        "top_points_stamp_cut": top_points_stamp_cut,
        "after_disable_points": after_disable_points,
        "svc_disable_camera": svc_disable_camera,
        "counts_at_disable_camera": counts_at_disable_camera,
        "stamps_at_disable_camera": stamps_at_disable_camera,
        "after_disable_camera": after_disable_camera,
        "svc_enable_camera": svc_enable_camera,
        "after_enable_camera": after_enable_camera,
        "svc_status": svc_status,
        "svc_hand": svc_hand,
        "svc_bad_op": svc_bad_op,
        "topic_names": topic_names,
        "all_counts": dict(state["counts"]),
        "clock_range": [min(state["clock"]), max(state["clock"])] if state["clock"] else [],
    }
finally:
    node.destroy_node()
    rclpy.shutdown()

print(json.dumps(out, ensure_ascii=False))
"""


# ---------------------------------------------------------------------------
# Фикстуры и тесты
# ---------------------------------------------------------------------------


def _make_metric_world(tmp_path: Path) -> Path:
    """Создаёт тестовый мир с плоской красно-серой мишенью на 1 м от верхней камеры."""
    world = tmp_path / "metric_world.sdf"
    world.write_text(
        """<?xml version="1.0"?>
<sdf version="1.6">
  <world name="metric_world">
    <gravity>0 0 -9.8</gravity>
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <scene>
      <ambient>0.8 0.8 0.8 1</ambient>
      <background>0.0 0.0 0.0 1</background>
    </scene>
    <light type="directional" name="sun">
      <pose>0 0 5 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <direction>0 0 -1</direction>
    </light>
    <!-- Плоская мишень перпендикулярна оптической оси камеры: верхняя грань z=1.49 м,
         расстояние до камеры (z=2.49 м) ровно 1 м. -->
    <model name="metric_target">
      <static>true</static>
      <pose>-0.25 0.0 1.48 0 0 0</pose>
      <link name="link">
        <visual name="target_face">
          <pose>0 0 0 0 0 0</pose>
          <geometry><box><size>0.8 0.8 0.02</size></box></geometry>
          <material>
            <ambient>0.75 0.75 0.75 1</ambient>
            <diffuse>0.75 0.75 0.75 1</diffuse>
          </material>
        </visual>
        <!-- Метка в известной точке мира (-0.15, -0.08, 1.49). -->
        <visual name="marker">
          <pose>0.10 -0.08 0.011 0 0 0</pose>
          <geometry><box><size>0.05 0.05 0.002</size></box></geometry>
          <material>
            <ambient>1.0 0.0 0.0 1</ambient>
            <diffuse>1.0 0.0 0.0 1</diffuse>
            <specular>0.0 0.0 0.0 1</specular>
          </material>
        </visual>
      </link>
    </model>
  </world>
</sdf>
""",
        encoding="utf-8",
    )
    return world


def test_installed_profiles_and_settings_validation(
    installed_workspace: InstalledWorkspace,
) -> None:
    """Профили установлены в чистом префиксе, валидируются и не используют Webots-формат."""
    ws = installed_workspace
    code = r"""
import copy
import json
import pathlib
import re
import tempfile
import yaml
from ament_index_python.packages import get_package_share_directory
from iiwa_utils import setting_loader as sl
from iiwa_utils.camera_profile import load_camera_profile

CYRILLIC = re.compile(r"[А-Яа-яЁё]")
share = pathlib.Path(get_package_share_directory("iiwa_config"))
profiles = {
    "d455_top": share / "config" / "cameras" / "d455_top.yaml",
    "d455_hand": share / "config" / "cameras" / "d455_hand.yaml",
}
loaded = {}
texts = {}
for name, path in profiles.items():
    assert path.is_file(), f"Профиль не установлен в чистом share: {path}"
    text = path.read_text(encoding="utf-8")
    texts[name] = text
    raw = yaml.safe_load(text)
    assert "range_finder" not in raw and "fieldOfView" not in text, (
        f"Профиль {name} всё ещё использует Webots-формат"
    )
    assert "webots" not in text.lower(), f"Профиль {name} содержит Webots-путь"
    for uri in re.findall(r"package://([A-Za-z0-9_]+)/([A-Za-z0-9_./-]+)", text):
        try:
            base = pathlib.Path(get_package_share_directory(uri[0]))
        except Exception as exc:
            raise AssertionError(f"Битый package:// в профиле {name}: {uri}: {exc}")
        assert (base / uri[1]).is_file(), f"Битый package:// в профиле {name}: {uri}"
    profile = load_camera_profile(str(path))
    loaded[name] = {
        "id": profile.id,
        "optical_frame": profile.optical_frame,
        "width": profile.width,
        "height": profile.height,
        "horizontal_fov": profile.horizontal_fov,
        "rgb_rate": profile.rgb_rate,
        "depth_rate": profile.depth_rate,
        "clip_near": profile.clip_near,
        "clip_far": profile.clip_far,
        "depth_min": profile.depth_min,
        "depth_max": profile.depth_max,
        "rgb_noise_stddev": profile.rgb_noise_stddev,
        "depth_noise_stddev": profile.depth_noise_stddev,
        "enabled": profile.enabled,
        "points_enabled": profile.points_enabled,
        "mount_kind": profile.mount.kind,
        "mount_position": list(profile.mount.position),
        "mount_orientation": list(profile.mount.orientation),
        "mount_link": profile.mount.link,
    }

setting_path = share / "config" / "setting.yaml"
settings = sl.build_settings(str(setting_path), check_files=True)
assert len(settings.digital_twin.gazebo.cameras) == 2, (
    f"В профиле настроек должны быть обе камеры: {settings.digital_twin.gazebo.cameras}"
)
assert len(settings.digital_twin.gazebo.camera_entries) == 2
entries = [
    {
        "path": entry.path,
        "points_enabled": entry.points_enabled,
    }
    for entry in settings.digital_twin.gazebo.camera_entries
]

# Корневой профиль репозитория проверяется через разрешение pkg:// в чистом префиксе.
import os
repo = pathlib.Path(os.environ.get("IIWA_REPO", "/nonexistent"))
root_profile = repo / "cobot-setting.yaml"
root_cameras = None
if root_profile.is_file():
    root_settings = sl.build_settings(str(root_profile), check_files=True)
    root_cameras = [
        {"path": entry.path, "points_enabled": entry.points_enabled}
        for entry in root_settings.digital_twin.gazebo.camera_entries
    ]

# Обратная совместимость и валидация новых ключей.
base = yaml.safe_load(setting_path.read_text(encoding="utf-8"))
base.pop("profile", None)
with tempfile.TemporaryDirectory() as td:
    tmp = pathlib.Path(td)
    disabled = copy.deepcopy(base)
    disabled["foxglove"]["enabled"] = False
    disabled["web"]["enabled"] = False
    disabled["digital_twin"]["gazebo"]["cameras"] = [
        {"path": "pkg://iiwa_config/config/cameras/absent_hand.yaml", "enabled": False},
        {"path": "pkg://iiwa_config/config/cameras/d455_top.yaml", "enabled": True, "points_enabled": False},
    ]
    p = tmp / "disabled.yaml"
    p.write_text(yaml.safe_dump(disabled, allow_unicode=True), encoding="utf-8")
    parsed = sl.build_settings(str(p), check_files=True)
    assert len(parsed.digital_twin.gazebo.cameras) == 1
    assert parsed.digital_twin.gazebo.cameras[0].endswith("d455_top.yaml")
    assert parsed.digital_twin.gazebo.camera_entries[0].points_enabled is False
    assert not parsed.digital_twin.gazebo.cameras[0].endswith("absent_hand.yaml")

    bad = copy.deepcopy(base)
    bad["foxglove"]["enabled"] = False
    bad["web"]["enabled"] = False
    bad["digital_twin"]["gazebo"]["cameras"] = [
        {"path": "pkg://iiwa_config/config/cameras/d455_top.yaml", "enabled": True, "points_enabled": "не-флаг"},
    ]
    bad_path = tmp / "bad_points.yaml"
    bad_path.write_text(yaml.safe_dump(bad, allow_unicode=True), encoding="utf-8")
    try:
        sl.build_settings(str(bad_path), check_files=True)
    except sl.SettingsError as exc:
        assert exc.code == "SETTINGS_INVALID_VALUE", f"Неожиданный код: {exc.code}"
        assert "points_enabled" in str(exc), f"Нет ключа в ошибке: {exc}"
        assert CYRILLIC.search(str(exc)), f"Ошибка не на русском: {exc}"
    else:
        raise AssertionError("Неверный тип points_enabled не был отклонён")

from iiwa_utils import camera_profile as cp
import xml.etree.ElementTree as ET
world_path = pathlib.Path(get_package_share_directory("iiwa_description")) / "gazebo" / "worlds" / "workspace.sdf"
resolved_top = cp.resolve_camera_configs([str(profiles["d455_top"])], [True])
with tempfile.TemporaryDirectory() as td:
    runtime_world = pathlib.Path(td) / "runtime_workspace.sdf"
    cp.prepare_runtime_world(str(world_path), str(runtime_world), resolved_top)
    tree = ET.parse(runtime_world)
    world = tree.getroot().find("world")
    model = next(m for m in world.findall("model") if m.get("name") == "d455_top")
    model_pose = [float(v) for v in model.findtext("pose").split()]
    link = next(l for l in model.findall("link") if l.get("name") == "optical_frame")
    sensor = next(
        (s for s in link.findall("sensor") if s.get("name") == "d455_top_rgbd"),
        None,
    )
    sensor_pose = [float(v) for v in sensor.findtext("pose").split()] if sensor is not None else None
    has_sensor_plugin = any(
        "sensors-system" in (plugin.get("filename") or "")
        for plugin in world.findall("plugin")
    )
runtime_info = {
    "pose": model_pose,
    "link_pose": [float(v) for v in link.findtext("pose").split()],
    "has_sensor": sensor is not None,
    "sensor_pose": sensor_pose,
    "has_sensor_plugin": has_sensor_plugin,
}
print(json.dumps({
    "loaded": loaded,
    "entries": entries,
    "root_cameras": root_cameras,
    "profiles_root": str(share),
    "runtime_world": runtime_info,
}, ensure_ascii=False))
"""
    result = _bash(
        ws,
        {**_clean_env(ws.home), "IIWA_REPO": str(REPO)},
        "python3 - <<'PY'\n" + code + "\nPY",
        timeout=60,
    )
    if result.returncode != 0:
        raise AssertionError(
            "Проверка установленных профилей завершилась ошибкой.\n"
            f"stdout:\n{result.stdout}\nstderr:\n{result.stderr}"
        )
    lines = [line for line in result.stdout.splitlines() if line.strip()]
    data = json.loads(lines[-1])

    top = data["loaded"]["d455_top"]
    hand = data["loaded"]["d455_hand"]
    assert top["id"] == TOP_ID and hand["id"] == HAND_ID
    assert top["optical_frame"] == TOP_FRAME
    assert hand["optical_frame"] == HAND_FRAME
    for profile_name, profile in data["loaded"].items():
        assert profile["width"] == 640 and profile["height"] == 480, profile
        assert abs(profile["horizontal_fov"] - 1.047) <= 0.01, profile
        assert profile["enabled"] is True and profile["points_enabled"] is True, profile
        assert profile["clip_near"] > 0 and profile["clip_far"] > profile["clip_near"], profile
        assert profile["depth_min"] > 0 and profile["depth_max"] > profile["depth_min"], profile
        assert profile["rgb_noise_stddev"] == 0.0 and profile["depth_noise_stddev"] == 0.0, profile
    assert top["mount_kind"] == "world"
    assert top["mount_position"] == [-0.25, 0.0, 2.49], top
    assert [round(v, 6) for v in top["mount_orientation"]] == [
        0.707107, -0.707107, 0.0, 0.0
    ], top
    _assert_top_optical_orientation(top["mount_orientation"])
    runtime_world = data["runtime_world"]
    assert runtime_world["has_sensor"] is True, runtime_world
    assert runtime_world["has_sensor_plugin"] is True, runtime_world
    expected_model_pose = [-0.25, 0.0, 2.49, math.pi, 0.0, -math.pi / 2.0]
    for actual, expected in zip(runtime_world["pose"], expected_model_pose):
        assert abs(actual - expected) <= 1e-9, (
            f"prepare_runtime_world задал неверную позу d455_top: {runtime_world['pose']}"
        )
    assert all(abs(v) <= 1e-9 for v in runtime_world["link_pose"]), runtime_world
    sensor_pose = runtime_world["sensor_pose"]
    assert sensor_pose is not None and len(sensor_pose) == 6, runtime_world
    assert all(abs(v) <= 1e-9 for v in sensor_pose[:3]), sensor_pose
    assert abs(sensor_pose[3] - math.pi / 2.0) <= 1e-9, sensor_pose
    assert abs(sensor_pose[4] + math.pi / 2.0) <= 1e-9, sensor_pose
    assert abs(sensor_pose[5]) <= 1e-9, sensor_pose
    assert top["rgb_rate"] == 30.0 and top["depth_rate"] == 15.0, top
    assert hand["mount_kind"] == "link"
    assert hand["mount_link"] == "camera_optical_frame"
    # Оба корневых профиля репозитория содержат обе включённые камеры.
    assert data["root_cameras"] is not None, "Не проверен cobot-setting.yaml"
    assert len(data["root_cameras"]) == 2, data["root_cameras"]
    assert any(p["path"].endswith("d455_hand.yaml") for p in data["root_cameras"])
    assert any(p["path"].endswith("d455_top.yaml") for p in data["root_cameras"])
    assert len(data["entries"]) == 2


def test_two_views_real_gazebo_headless(
    installed_workspace: InstalledWorkspace,
    tmp_path: Path,
) -> None:
    """«Два ракурса»: обе камеры, TF, частота и следование ручной камеры за рукой."""
    ws = installed_workspace
    setting = _write_setting(
        ws,
        tmp_path / "two_views.yaml",
        [
            {"path": HAND_PROFILE, "enabled": True, "points_enabled": True},
            {"path": TOP_PROFILE, "enabled": True, "points_enabled": True},
        ],
    )
    session = LaunchSession(ws, setting, timeout=45.0, log_path=tmp_path / "two_views.log")
    try:
        log = session.wait_for_ready(timeout=50.0)
        assert "DISPLAY" not in session.env
        data = _run_ros_python(ws, session.env, TWO_VIEWS_PROBE, timeout=115)
    finally:
        session.stop()

    assert "d455_top" in log or "Камера" in log or "камер" in log.lower()
    # Топики RGB, глубины, CameraInfo и облака точек обеих камер.
    for cid in (TOP_ID, HAND_ID):
        for kind in ("rgb", "depth", "info", "points"):
            key = f"{cid}/{kind}"
            assert data["counts"][key] > 0, f"Не получены сообщения {key}: {data['counts']}"
        rgb = data["image_meta"][f"{cid}/rgb"]
        depth = data["image_meta"][f"{cid}/depth"]
        assert (rgb["width"], rgb["height"]) == (640, 480), rgb
        assert rgb["encoding"] in ("rgb8", "bgr8"), rgb
        assert rgb["step"] == 640 * 3 and rgb["data_len"] == 640 * 480 * 3, rgb
        assert (depth["width"], depth["height"]) == (640, 480), depth
        assert depth["encoding"] == "32FC1", depth
        assert depth["step"] == 640 * 4 and depth["data_len"] == 640 * 480 * 4, depth
        expected_frame = TOP_FRAME if cid == TOP_ID else HAND_FRAME
        assert rgb["frame_id"] == expected_frame, rgb
        assert depth["frame_id"] == expected_frame, depth
        assert data["ci"][cid]["frame_id"] == expected_frame, data["ci"]
        assert (data["ci"][cid]["width"], data["ci"][cid]["height"]) == (640, 480)
        k = data["ci"][cid]["k"]
        p = data["ci"][cid]["p"]
        assert len(k) == 9 and len(p) == 12 and len(data["ci"][cid]["d"]) == 5
        assert len(data["ci"][cid]["r"]) == 9
        fx, fy, cx, cy = k[0], k[4], k[2], k[5]
        assert 500.0 < fx < 620.0 and abs(fx - fy) < 1.0, k
        assert abs(cx - 320.0) < 1.0 and abs(cy - 240.0) < 1.0, k
        assert abs(p[0] - fx) < 1e-6 and abs(p[5] - fy) < 1e-6
        assert abs(p[2] - cx) < 1e-6 and abs(p[6] - cy) < 1e-6
        assert p[3] == 0.0 and p[7] == 0.0 and p[11] == 0.0
        # Кадры не пустые и не инфраструктурная заглушка.
        rgb_stats = data["last_pixels"][f"{cid}/rgb"]
        assert rgb_stats["std"] > 1.0, f"RGB {cid} однотонный: {rgb_stats}"
        depth_stats = data["last_pixels"][f"{cid}/depth"]
        assert depth_stats["finite_count"] > 1000, f"Глубина {cid} без валидных точек: {depth_stats}"
        assert depth_stats["inf_count"] == 0, f"В глубине {cid} остался inf: {depth_stats}"
        # CameraInfo и облако точек соответствуют формату и кадру.
        points_key = f"{cid}/points"
        points = data["points_meta"][points_key]
        assert points["width"] == 640 and points["height"] == 480, points
        assert points["point_step"] >= 12 and points["row_step"] == points["width"] * points["point_step"]
        assert points["data_len"] == points["height"] * points["row_step"], points
        assert points["frame_id"] == expected_frame, points
        field_names = [f[0] for f in points["fields"]]
        assert {"x", "y", "z"} <= set(field_names), points["fields"]
        assert points["sample"]["finite_count"] > 100, points["sample"]

    # Частоты по симуляционным меткам: верхняя RGB ~30 Гц, глубина ~15 Гц.
    top_rgb_rate = data["rates"]["d455_top/rgb"]["rate"]
    top_depth_rate = data["rates"]["d455_top/depth"]["rate"]
    assert 23.0 <= top_rgb_rate <= 33.0, f"Частота RGB d455_top: {top_rgb_rate}"
    assert 11.0 <= top_depth_rate <= 17.0, f"Частота глубины d455_top: {top_depth_rate}"
    assert data["rates"]["d455_top/rgb"]["count"] >= 24
    assert data["rates"]["d455_top/depth"]["count"] >= 12
    # Метки времени — симуляционные, не эпоха Unix.
    clock_min, clock_max = data["clock_range"]
    assert clock_max > clock_min + 1.0
    for key, rate in data["rates"].items():
        assert rate["first"] < 1000.0 and rate["last"] < 1000.0, (
            f"Метка времени {key} похожа на системную эпоху: {rate}"
        )
        assert rate["first"] >= clock_min - 0.2 and rate["last"] <= clock_max + 0.2, (
            f"Метка времени {key} вне симуляционного /clock: {rate}, clock={data['clock_range']}"
        )

    # TF: ручная камера следует креплению и движению руки; верхняя неподвижна.
    assert data["transforms"]["camera_optical_frame"][0] == "camera_hand", (
        "camera_optical_frame должен быть закреплён на camera_hand"
    )
    assert data["transforms"]["d455_top_optical_frame"][0] == "world"
    _assert_top_optical_orientation(data["transforms"]["d455_top_optical_frame"][2])
    assert data["action"]["accepted"], f"Цель движения руки не принята: {data['action']}"
    assert data["action"]["done"], f"Движение руки не завершено: {data['action']}"
    assert data["action"].get("error_code", 1) == 0, data["action"]
    hi = data["hand_initial_pose"][0]
    hf = data["hand_final_pose"][0]
    hand_shift = sum((hf[i] - hi[i]) ** 2 for i in range(3)) ** 0.5
    assert hand_shift > 0.02, f"Поза d455_hand не изменилась после движения руки: {hi} -> {hf}"
    assert data["final_hand_rgb"]["sha1"] != data["initial_hand_rgb"]["sha1"], (
        "Изображение ручной камеры не изменилось после движения руки"
    )
    top_i = data["top_initial_pose"][0]
    top_f = data["top_final_pose"][0]
    top_shift = sum((top_f[i] - top_i[i]) ** 2 for i in range(3)) ** 0.5
    assert top_shift < 1e-4, f"Верхняя камера сдвинулась: {top_i} -> {top_f}"
    for actual, expected in ((top_i, [-0.25, 0.0, 2.49]), (top_f, [-0.25, 0.0, 2.49])):
        for a, e in zip(actual, expected):
            assert abs(a - e) < 1e-4, f"Поза верхней камеры не (-0.25,0,2.49): {actual}"
    # Оптическая ось верхней камеры +Z направлена вниз (world -Z).
    # Верхняя камера видит стол: глубина конечна и близка к расстоянию до столешницы.
    top_depth = data["top_initial_depth"]
    assert 0.8 < top_depth["median"] < 3.0, f"Верхняя камера не видит стол: {top_depth}"
    assert top_depth["finite_count"] > 10000, top_depth
    # В верхнем RGB видны оранжевые акценты звеньев из COLLADA (не один бежевый URDF-цвет).
    top_rgb = data["top_initial_rgb"]
    assert top_rgb["orange_pixels"] >= 100, (
        "В RGB верхней камеры не видны оранжевые акценты материалов COLLADA "
        f"(URDF перекрывает цвета DAE?): {top_rgb}"
    )


def test_metric_target_projection_and_nan_headless(
    installed_workspace: InstalledWorkspace,
    tmp_path: Path,
) -> None:
    """«Метрика»: глубина 1±0.01 м, проекция ≤1 px, NaN для невалидных точек, без DISPLAY."""
    ws = installed_workspace
    world = _make_metric_world(tmp_path)
    # В синтетическом метрическом мире робот уводится из-под камеры, чтобы
    # мишень на 1 м не перекрывалась его звеном; проверяется метрика камеры.
    setting = _write_setting(
        ws,
        tmp_path / "metric.yaml",
        [{"path": TOP_PROFILE, "enabled": True, "points_enabled": True}],
        world=str(world),
        robot_position="3.0 0 0.79",
    )
    session = LaunchSession(ws, setting, timeout=45.0, log_path=tmp_path / "metric.log")
    try:
        session.wait_for_ready(timeout=50.0)
        assert "DISPLAY" not in session.env
        data = _run_ros_python(ws, session.env, METRIC_PROBE, timeout=80)
    finally:
        session.stop()

    assert data["depth_encoding"] == "32FC1", data["depth_encoding"]
    assert data["depth_frame"] == TOP_FRAME
    assert (data["depth_width"], data["depth_height"]) == (640, 480)
    assert data["depth_step"] == 640 * 4
    assert data["depth_data_len"] == 640 * 480 * 4
    assert data["rgb_encoding"] in ("rgb8", "bgr8")
    assert data["rgb_frame"] == TOP_FRAME
    assert (data["rgb_width"], data["rgb_height"]) == (640, 480)
    assert data["info"]["frame_id"] == TOP_FRAME
    assert data["stamps_aligned"], (
        "Метки RGB/depth/CameraInfo/points должны совпадать: "
        f"{data['depth_stamp']}, {data['rgb_stamp']}, {data['info_stamp']}, {data['points_stamp']}"
    )

    # Центральная глубина мишени на расстоянии 1 м.
    assert data["center_mean"] is not None
    assert abs(data["center_mean"] - 1.0) <= 0.01, (
        f"Центральная глубина {data['center_mean']} не 1±0.01 м"
    )
    assert abs(data["center_min"] - 1.0) <= 0.01 and abs(data["center_max"] - 1.0) <= 0.01

    # Невалидные/далёкие точки — NaN, а не 0/inf/мусор.
    assert data["depth_nan"] > 1000, f"Ожидались NaN вне мишени: {data['depth_nan']}"
    assert data["depth_inf"] == 0, "В 32FC1 остался inf"
    assert data["depth_zero"] == 0, "В 32FC1 есть нулевые (невалидные) пиксели"
    assert data["depth_min"] >= 0.1 - 1e-6 and data["depth_max"] <= 5.0 + 1e-6, (
        data["depth_min"], data["depth_max"]
    )
    finite = data["depth_finite"]
    assert abs(finite / (640 * 480) - 0.0) > 0.05 and finite < 640 * 480

    # Проекция известной 3D-точки через CameraInfo и оптический кадр.
    assert data["red_pixels"] > 20, f"Красная метка не найдена в RGB: {data['red_pixels']}"
    assert data["projection_error"] is not None
    assert data["projection_error"] <= 1.0, (
        f"Проекция точки отличается на {data['projection_error']} px: "
        f"центроид {data['red_centroid']}, ожидалось {data['expected_pixel']}"
    )
    q_tf = data["transforms"]["d455_top_optical_frame"][2]
    # +Z оптического кадра смотрит вниз (world -Z), кадр повёрнут на -90°
    # вокруг вертикали: optical +X → world -Y, optical +Y → world -X.
    _assert_top_optical_orientation(q_tf)

    # Облако точек: XYZ во float32, центральная точка около (0,0,1), невалидные NaN.
    field_names = [f[0] for f in data["points_fields"]]
    assert field_names[:3] == ["x", "y", "z"], data["points_fields"]
    assert data["points_step"] == 12 and data["points_row_step"] == 640 * 12
    assert data["points_data_len"] == 480 * 640 * 12
    assert data["points_nan"] > 1000, data["points_nan"]
    px, py, pz = data["points_center"]
    assert math.isfinite(px) and math.isfinite(py) and math.isfinite(pz)
    assert abs(pz - 1.0) <= 0.01, data["points_center"]
    assert abs(px) <= 0.01 and abs(py) <= 0.01, data["points_center"]
    corner = data["points_corner"]
    assert all(math.isnan(v) for v in corner), f"Невалидная точка облака не NaN: {corner}"


def test_economy_resources_and_independent_switches_headless(
    installed_workspace: InstalledWorkspace,
    tmp_path: Path,
) -> None:
    """«Экономия ресурсов»: верхняя без облака, ручная выключена; свежие кадры и переключатели."""
    ws = installed_workspace
    setting = _write_setting(
        ws,
        tmp_path / "economy.yaml",
        [
            {"path": TOP_PROFILE, "enabled": True, "points_enabled": False},
            {"path": HAND_PROFILE, "enabled": False},
        ],
    )
    session = LaunchSession(ws, setting, timeout=45.0, log_path=tmp_path / "economy.log")
    try:
        session.wait_for_ready(timeout=50.0)
        assert "DISPLAY" not in session.env
        gz_topics = _bash(ws, session.env, "gz topic -l", timeout=15)
        assert gz_topics.returncode == 0, gz_topics.stderr
        gz_topic_list = gz_topics.stdout
        data = _run_ros_python(ws, session.env, ECONOMY_PROBE, timeout=75)
    finally:
        session.stop()

    # Отключённая ручная камера не создаёт ни сенсора Gazebo, ни топиков.
    assert "d455_hand_rgbd" not in gz_topic_list, (
        f"Сенсор выключенной ручной камеры запущен в Gazebo:\n{gz_topic_list}"
    )
    assert "d455_top_rgbd" in gz_topic_list, (
        f"Сенсор верхней камеры не найден в Gazebo:\n{gz_topic_list}"
    )
    initial_counts = data["initial"]["counts"]
    for key in ("top_rgb", "top_depth", "top_info"):
        assert initial_counts.get(key, 0) > 0, f"Верхняя камера не публикует {key}: {initial_counts}"
    assert initial_counts.get("top_points", 0) == 0, initial_counts
    for key in ("hand_rgb", "hand_depth", "hand_info", "hand_points"):
        assert initial_counts.get(key, 0) == 0, f"Выключенная камера публикует {key}: {initial_counts}"
    initial_topics = data["initial"]["topic_names"]
    assert "/cameras/d455_top/points" not in initial_topics, (
        "Отключённый поток точек верхней камеры объявлен уже при старте"
    )
    topic_names = data["topic_names"]
    assert "/cameras/d455_top/rgb" in topic_names
    assert "/cameras/d455_top/depth" in topic_names
    assert "/cameras/d455_top/camera_info" in topic_names
    assert "/cameras/d455_top/points" not in topic_names, (
        "Отключённый поток точек верхней камеры не должен объявляться"
    )
    for prefix in (
        "/cameras/d455_hand/rgb",
        "/cameras/d455_hand/depth",
        "/cameras/d455_hand/camera_info",
        "/cameras/d455_hand/points",
    ):
        assert prefix not in topic_names, f"Топик выключенной камеры объявлен: {prefix}"

    # Независимое включение потока точек верхней камеры.
    assert data["svc_enable_points"]["success"], data["svc_enable_points"]
    assert data["svc_enable_points"]["points_enabled"] is True
    assert data["svc_enable_points"]["enabled"] is True
    assert len(data["after_enable_points"]["top_points_stamps"]) > 0, (
        "После enable_points облако точек не публикуется"
    )
    assert data["after_enable_points"]["counts"].get("top_rgb", 0) > data["before_enable_points"].get("top_rgb", 0)
    assert data["after_enable_points"]["counts"].get("top_depth", 0) > data["before_enable_points"].get("top_depth", 0)

    # Отключение потока точек: новые сообщения не приходят.
    assert data["svc_disable_points"]["success"], data["svc_disable_points"]
    assert data["svc_disable_points"]["points_enabled"] is False
    assert data["after_disable_points"].get("top_points", 0) == data["counts_at_disable_points"].get("top_points", 0), (
        "После disable_points продолжают приходить облака точек"
    )
    assert data["after_disable_points"].get("top_rgb", 0) > data["counts_at_disable_points"].get("top_rgb", 0)

    # Отключение камеры: свежие RGB/depth/CameraInfo перестают приходить.
    assert data["svc_disable_camera"]["success"], data["svc_disable_camera"]
    assert data["svc_disable_camera"]["enabled"] is False
    assert data["after_disable_camera"].get("top_rgb", 0) == data["counts_at_disable_camera"].get("top_rgb", 0), (
        "После disable камеры продолжаются RGB-кадры"
    )
    assert data["after_disable_camera"].get("top_depth", 0) == data["counts_at_disable_camera"].get("top_depth", 0), (
        "После disable камеры продолжается глубина"
    )
    assert data["after_disable_camera"].get("top_info", 0) == data["counts_at_disable_camera"].get("top_info", 0), (
        "После disable камеры продолжается CameraInfo"
    )

    # Повторное включение камеры даёт только свежие кадры (метки новее прежних).
    assert data["svc_enable_camera"]["success"], data["svc_enable_camera"]
    assert data["svc_enable_camera"]["enabled"] is True
    assert data["after_enable_camera"]["counts"].get("top_rgb", 0) > data["after_disable_camera"].get("top_rgb", 0)
    assert data["after_enable_camera"]["counts"].get("top_depth", 0) > data["after_disable_camera"].get("top_depth", 0)
    rgb_stamps = data["after_enable_camera"]["rgb_stamps"]
    depth_stamps = data["after_enable_camera"]["depth_stamps"]
    assert rgb_stamps and max(rgb_stamps) > data["stamps_at_disable_camera"]["rgb"]
    assert depth_stamps and max(depth_stamps) > data["stamps_at_disable_camera"]["depth"]
    # После disable_points включение камеры не возвращает облако точек само по себе.
    assert data["after_enable_camera"]["counts"].get("top_points", 0) == data["after_disable_points"].get("top_points", 0)

    # Статус и ошибки для выключенной/неизвестной камеры и неверной операции.
    assert data["svc_status"]["success"], data["svc_status"]
    assert data["svc_status"]["enabled"] is True and data["svc_status"]["points_enabled"] is False
    assert data["svc_hand"]["success"] is False, data["svc_hand"]
    assert data["svc_hand"]["code"] == "CAMERA_NOT_FOUND", data["svc_hand"]
    assert CYRILLIC.search(data["svc_hand"]["message"]), data["svc_hand"]
    assert data["svc_bad_op"]["success"] is False, data["svc_bad_op"]
    assert data["svc_bad_op"]["code"] == "INVALID_OPERATION", data["svc_bad_op"]
    assert CYRILLIC.search(data["svc_bad_op"]["message"]), data["svc_bad_op"]


def test_repeated_camera_launch_stops_without_orphans(
    installed_workspace: InstalledWorkspace,
    tmp_path: Path,
) -> None:
    """Повторный запуск и остановка симуляции с камерами не оставляют процессов-сирот."""
    ws = installed_workspace
    setting = _write_setting(
        ws,
        tmp_path / "repeat.yaml",
        [{"path": TOP_PROFILE, "enabled": True, "points_enabled": False}],
    )
    for index in range(2):
        session = LaunchSession(
            ws,
            setting,
            timeout=45.0,
            log_path=tmp_path / f"repeat_{index}.log",
        )
        try:
            session.wait_for_ready(timeout=50.0)
            # Убеждаемся, что сенсор реально выдаёт кадр до остановки.
            probe = r"""
import json, time, rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
rclpy.init()
node = Node("repeat_probe")
stamps = []
node.create_subscription(Image, "/cameras/d455_top/depth", lambda m: stamps.append(m.header.stamp.sec), 10)
deadline = time.monotonic() + 12.0
while time.monotonic() < deadline and not stamps:
    rclpy.spin_once(node, timeout_sec=0.05)
node.destroy_node()
rclpy.shutdown()
print(json.dumps({"frames": len(stamps)}))
"""
            result = _run_ros_python(ws, session.env, probe, timeout=20)
            assert result["frames"] > 0, f"Запуск {index}: камера не выдала кадр"
        finally:
            session.stop()
        assert not _marker_pids(session.partition), (
            f"После остановки запуска {index} остались процессы"
        )
