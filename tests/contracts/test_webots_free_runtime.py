"""Контрактные тесты этапа 18: «Работа без Webots».

Проверяются два сценария спецификации webots-free-runtime:
- «Чистая установка»: сборка на чистой Ubuntu и в Docker, реальный запуск
  миров workspace и empty, оба RGB-D сенсора и планировщики проходят проверку
  без обращения к Webots, его переменным среды и пакетам webots_ros2.
- «Охраняемые области»: итоговые деревья src/iiwa_controller, src/iiwa_sunrise
  и doc идентичны исходному коммиту db2751b, а оставшиеся ссылки pkg://,
  package://, Xacro, Docker и CLI разрешаются.
"""

from __future__ import annotations

import ast
import base64
import json
import math
import os
import re
import shlex
import shutil
import signal
import socket
import subprocess
import time
import uuid
import xml.etree.ElementTree as ET
from array import array
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import pytest
import yaml

from cobot.commands.verification import algorithm_registry
from tests.system import harness


REPO = Path(__file__).resolve().parents[2]
SRC = REPO / "src"
REF_REV = "db2751bc784382cad72a32ea4dac8dc0d916f6a5"
READY_MARKER = "Готовность симуляции Gazebo подтверждена"
WEBOTS_TEXT = re.compile(r"webots|cyberbotics", re.IGNORECASE)
WEBOTS_RUNTIME = re.compile(
    r"(?<![A-Za-z0-9_/])webots(?![A-Za-z0-9_])|webots_ros2|webots_launcher|"
    r"WEBOTS_HOME|WebotsLauncher|cyberbotics|/usr/local/webots",
    re.IGNORECASE,
)
LEGACY_NAMES = re.compile(
    r"(?<![A-Za-z0-9_])(camera_spawner|object_spawner|camera_config|"
    r"__protospawner|webots_spawn|xacro2proto|Ros2Supervisor|"
    r"spawn_node_from_string)(?![A-Za-z0-9_])"
)
TEXT_SUFFIXES = {
    ".py", ".xml", ".txt", ".md", ".yaml", ".yml", ".json", ".sh", ".bash",
    ".sdf", ".urdf", ".xacro", ".proto", ".wbt", ".material", ".config",
    ".html", ".css", ".js", ".toml", ".cfg", ".ini", ".cmake", ".action",
    ".srv", ".msg", ".h", ".hpp", ".cpp", ".c", ".launch", ".rviz",
}
TEXT_NAMES = {"Dockerfile", "Makefile", ".dockerignore", ".gitignore"}
PROTECTED_PATHS = ("src/iiwa_controller", "src/iiwa_sunrise", "doc")
PROJECT_PACKAGES = (
    "iiwa_msgs",
    "iiwa_config",
    "iiwa_description",
    "iiwa_utils",
    "iiwa_planning",
    "iiwa_web",
    "iiwa_simulation",
    "iiwa_bringup",
    "iiwa_visualization",
)
REMOVED_LEGACY_PATHS = (
    "scripts/install_webots.sh",
    "src/iiwa_description/worlds",
    "src/iiwa_description/worlds/iiwa.wbt",
    "src/iiwa_description/worlds/iiwa_control_cabinet.wbt",
    "src/iiwa_description/worlds/simple_world.wbt",
    "src/iiwa_description/resource/protos",
    "src/iiwa_utils/iiwa_utils/camera_spawner.py",
    "src/iiwa_utils/iiwa_utils/object_spawner.py",
    "src/iiwa_utils/iiwa_utils/camera_config.py",
    "src/iiwa_bringup/launch/__protospawner.launch.py",
    "src/iiwa_bringup/launch/webots_spawn.launch.py",
)


@dataclass(frozen=True)
class CleanWorkspace:
    """Изолированный чистый префикс локальной сборки Ubuntu."""

    root: Path
    install: Path
    build: Path
    log: Path
    workdir: Path
    home: Path


@dataclass(frozen=True)
class DockerImages:
    """Образы этапа 18, собранные под уникальными тестовыми тегами."""

    prefix: str
    ros_core: str
    ros_base: str
    lwc: str
    sim: str
    revision: str
    version: str


# ---------------------------------------------------------------------------
# Общие вспомогательные функции
# ---------------------------------------------------------------------------


def _run(
    args: list[str],
    *,
    cwd: Path = REPO,
    env: dict[str, str] | None = None,
    timeout: float = 120.0,
) -> subprocess.CompletedProcess[str]:
    """Запускает внешнюю команду в текстовом режиме."""
    return subprocess.run(
        args,
        cwd=str(cwd),
        env=env,
        stdin=subprocess.DEVNULL,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=timeout,
    )


def _git_revision() -> str:
    """Возвращает полную ревизию HEAD рабочей копии."""
    result = _run(["git", "rev-parse", "HEAD"], timeout=30.0)
    assert result.returncode == 0, f"Не удалось определить HEAD: {result.stderr}"
    return result.stdout.strip()


def _project_version() -> str:
    """Читает версию проекта из корневого setup.py."""
    match = re.search(
        r'version\s*=\s*["\']([^"\']+)["\']',
        (REPO / "setup.py").read_text(encoding="utf-8"),
    )
    assert match, "В setup.py не найдена версия проекта"
    return match.group(1)


def _tracked_files() -> list[str]:
    """Возвращает список отслеживаемых git файлов."""
    result = _run(["git", "ls-files", "-z"], timeout=30.0)
    assert result.returncode == 0, f"git ls-files завершился ошибкой: {result.stderr}"
    return sorted(item for item in result.stdout.split("\0") if item)


def _is_active_path(relative: str) -> bool:
    """Определяет файл активного контура без документации и защищённых областей."""
    excluded_prefixes = (
        "doc/",
        "openspec/",
        "tests/",
        ".agents/",
        ".git/",
        "src/iiwa_controller/",
        "src/iiwa_sunrise/",
    )
    if any(relative == prefix[:-1] or relative.startswith(prefix) for prefix in excluded_prefixes):
        return False
    if relative in ("README.md", "README_en.md"):
        return False
    if "/web/vendor/" in relative or relative.endswith(".FCBak"):
        return False
    return True


def _is_text_file(relative: str) -> bool:
    """Проверяет, что отслеживаемый файл является текстовым по расширению."""
    path = Path(relative)
    return path.name in TEXT_NAMES or path.suffix.lower() in TEXT_SUFFIXES


def _active_text_files() -> list[tuple[str, Path]]:
    """Возвращает текстовые файлы активного контура из git ls-files."""
    result: list[tuple[str, Path]] = []
    for relative in _tracked_files():
        if not _is_active_path(relative) or not _is_text_file(relative):
            continue
        path = REPO / relative
        if path.is_file():
            result.append((relative, path))
    return result


def _clean_env(home: Path) -> dict[str, str]:
    """Минимальное окружение без унаследованных путей, DISPLAY и WEBOTS_HOME."""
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


def _free_port() -> int:
    """Возвращает свободный TCP-порт на 127.0.0.1."""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return int(sock.getsockname()[1])


def _port_is_free(port: int) -> bool:
    """Проверяет, что TCP-порт на 127.0.0.1 свободен."""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        return sock.connect_ex(("127.0.0.1", int(port))) != 0


def _marker_pids(partition: str) -> list[int]:
    """Возвращает живые процессы с уникальной меткой GZ_PARTITION."""
    needle = f"GZ_PARTITION={partition}".encode("utf-8")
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
        except (OSError, PermissionError):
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


def _wait_no_marker_pids(partition: str, timeout: float = 10.0) -> list[int]:
    """Ждёт завершения процессов сессии и добивает только свои оставшиеся PID."""
    deadline = time.monotonic() + float(timeout)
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
        time.sleep(0.4)
        pids = _marker_pids(partition)
    return pids


def _write_setting(
    source_profile: Path,
    target: Path,
    *,
    world: str,
    web_port: int,
) -> Path:
    """Создаёт настройки симуляции с выбранным миром, API и двумя камерами."""
    data = yaml.safe_load(source_profile.read_text(encoding="utf-8"))
    assert isinstance(data, dict), f"Профиль настроек не словарь: {source_profile}"
    data.pop("profile", None)
    data["runtime"] = {
        "mode": "simulation",
        "backend": "local",
        "viewer": "headless",
    }
    data["digital_twin"]["gazebo"]["world"] = (
        f"pkg://iiwa_description/gazebo/worlds/{world}.sdf"
    )
    data["digital_twin"]["gazebo"]["cameras"] = [
        {
            "path": "pkg://iiwa_config/config/cameras/d455_hand.yaml",
            "enabled": True,
            "points_enabled": True,
        },
        {
            "path": "pkg://iiwa_config/config/cameras/d455_top.yaml",
            "enabled": True,
            "points_enabled": True,
        },
    ]
    data["foxglove"]["enabled"] = False
    data["foxglove"]["port"] = _free_port()
    data["web"]["enabled"] = True
    data["web"]["host"] = "0.0.0.0"
    data["web"]["port"] = int(web_port)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(
        yaml.safe_dump(data, allow_unicode=True, sort_keys=False), encoding="utf-8"
    )
    return target


def _offset_target(joints: list[float]) -> list[float]:
    """Строит небольшую достижимую цель по joint1 без выхода за предел."""
    target = [float(value) for value in joints]
    candidate = target[0] + 0.06
    if candidate > 2.6:
        candidate = target[0] - 0.06
    target[0] = max(-2.6, min(2.6, candidate))
    return target


def _decode_depth(data: dict[str, Any]) -> list[float]:
    """Декодирует глубину float32 little-endian и возвращает конечные значения."""
    assert data.get("encoding") == "float32le", data.get("encoding")
    raw = base64.b64decode(data["data"])
    values = array("f")
    values.frombytes(raw)
    if os.sys.byteorder != "little":
        values.byteswap()
    return [float(value) for value in values if math.isfinite(float(value))]


def _check_two_rgbd_streams(api: harness.ApiServer, timeout: float = 45.0) -> dict[str, Any]:
    """Проверяет, что обе камеры выдают свежие RGB и глубину 640×480."""
    cameras_response = api.get("/api/v1/cameras", timeout=10.0)
    assert cameras_response.status_code == 200, cameras_response.text[:1000]
    cameras = {
        str(item.get("id")): item
        for item in cameras_response.json().get("cameras", [])
        if isinstance(item, dict)
    }
    for camera_id in ("d455_hand", "d455_top"):
        entry = cameras.get(camera_id)
        assert entry is not None, f"В API нет камеры {camera_id}: {sorted(cameras)}"
        assert entry.get("available") is True, f"Камера {camera_id} недоступна: {entry}"
        assert entry.get("enabled") is True, f"Камера {camera_id} выключена: {entry}"

    streams = [
        (camera_id, stream)
        for camera_id in ("d455_hand", "d455_top")
        for stream in ("rgb", "depth")
    ]
    baseline: dict[tuple[str, str], float] = {}
    latest: dict[tuple[str, str], dict[str, Any]] = {}
    for camera_id, stream in streams:
        response = api.get(f"/api/v1/cameras/{camera_id}/{stream}", timeout=10.0)
        assert response.status_code == 200, response.text[:1000]
        frame = response.json()
        assert frame.get("success") is True, frame
        assert int(frame.get("width", 0)) == 640 and int(frame.get("height", 0)) == 480, (
            camera_id,
            stream,
            frame.get("width"),
            frame.get("height"),
        )
        if stream == "rgb":
            assert frame.get("encoding") == "png" and frame.get("mime") == "image/png", (
                camera_id,
                frame.get("encoding"),
                frame.get("mime"),
            )
            assert len(str(frame.get("data", ""))) > 100, f"Пустой RGB кадр {camera_id}"
        else:
            finite = _decode_depth(frame)
            assert finite and any(value > 0.0 for value in finite), (
                f"Глубина {camera_id} без положительных конечных значений"
            )
        baseline[(camera_id, stream)] = float(frame.get("stamp", 0.0))
        latest[(camera_id, stream)] = frame

    updated: dict[tuple[str, str], float] = {}

    def check() -> Any:
        for camera_id, stream in streams:
            key = (camera_id, stream)
            response = api.get(f"/api/v1/cameras/{camera_id}/{stream}", timeout=10.0)
            if response.status_code != 200:
                continue
            frame = response.json()
            stamp = float(frame.get("stamp", 0.0))
            if stamp > baseline[key]:
                latest[key] = frame
                updated[key] = stamp
        return len(updated) == len(streams)

    harness.wait_until(
        check,
        timeout=timeout,
        interval=0.2,
        message="обновление четырёх потоков RGB-D обеих камер",
    )
    return {
        f"{camera_id}/{stream}": {
            "stamp": float(latest[(camera_id, stream)].get("stamp", 0.0)),
            "width": int(latest[(camera_id, stream)].get("width", 0)),
            "height": int(latest[(camera_id, stream)].get("height", 0)),
        }
        for camera_id, stream in streams
    }


def _check_world_sensors_and_planners(
    api: harness.ApiServer,
    *,
    world: str,
) -> dict[str, Any]:
    """Проверяет мир, семь осей, оба сенсора, реестр и реальное планирование."""
    ready = api.wait_ready(timeout=150.0, require_cameras=True)
    assert ready.get("health"), "API не вернул состояние системы"
    simulation = api.get("/api/v1/simulation/status", timeout=10.0)
    assert simulation.status_code == 200, simulation.text[:1000]
    status = simulation.json()
    assert status.get("in_simulation") is True, status
    assert status.get("consistent") is True and status.get("stale") is False, status
    assert status.get("world_name") == world, (
        f"Ожидался мир {world}, получен {status.get('world_name')!r}"
    )
    assert int(status.get("revision", 0)) > 0, status

    joints_response = api.get("/api/v1/robot/joints", timeout=10.0)
    assert joints_response.status_code == 200, joints_response.text[:1000]
    joints_data = joints_response.json()
    assert joints_data.get("names") == [f"joint{i}" for i in range(1, 8)], joints_data
    positions = [float(value) for value in joints_data.get("positions", [])]
    assert len(positions) == 7 and all(math.isfinite(value) for value in positions), positions

    planners_response = api.get("/api/v1/planners", timeout=15.0)
    assert planners_response.status_code == 200, planners_response.text[:1000]
    planners = {
        str(item.get("id")): item
        for item in planners_response.json().get("planners", [])
        if isinstance(item, dict)
    }
    expected = algorithm_registry(REPO)
    missing = [
        algorithm_id
        for algorithm_id in expected
        if not (planners.get(algorithm_id) or {}).get("available")
    ]
    assert not missing, f"Планировщики недоступны в мире {world}: {missing}"

    def _idle() -> Any:
        response = api.get("/api/v1/motion/status", timeout=10.0)
        if response.status_code != 200:
            return None
        data = response.json()
        if data.get("state") in ("IDLE", "READY") and not data.get("locked"):
            return data
        return None

    harness.wait_until(_idle, timeout=45.0, interval=0.2, message="IDLE планировщика")
    target = _offset_target(positions)
    plan_response = api.post(
        "/api/v1/motion/joints",
        {
            "joints": target,
            "pipeline": "pilz",
            "planner": "PTP",
            "velocity_scale": 0.2,
            "acceleration_scale": 0.1,
            "mode": "plan_only",
        },
        timeout=20.0,
    )
    assert plan_response.status_code == 202, plan_response.text[:1000]
    task_id = str(plan_response.json().get("task_id", ""))
    assert task_id, plan_response.text
    task = api.wait_task(task_id, timeout=90.0)
    assert task.get("state") == "succeeded", task
    result_response = api.get(f"/api/v1/tasks/{task_id}/result", timeout=15.0)
    assert result_response.status_code == 200, result_response.text[:1000]
    result = result_response.json()
    assert result.get("trajectory_id"), result
    after = api.joints()
    drift = max(abs(a - b) for a, b in zip(positions, after))
    assert drift < 0.02, f"plan_only сдвинул суставы в мире {world} на {drift}"

    camera_summary = _check_two_rgbd_streams(api, timeout=45.0)
    return {
        "world": world,
        "revision": int(status.get("revision", 0)),
        "cameras": camera_summary,
        "planners_total": len(expected),
        "trajectory_id": str(result["trajectory_id"]),
    }


def _write_import_guard(directory: Path) -> None:
    """Создаёт sitecustomize с запретом импорта любых модулей Webots."""
    directory.mkdir(parents=True, exist_ok=True)
    (directory / "sitecustomize.py").write_text(
        "import sys\n"
        "class _BlockWebots:\n"
        "    def find_spec(self, fullname, path=None, target=None):\n"
        "        if (fullname == 'webots' or fullname.startswith('webots.')\n"
        "                or fullname == 'webots_ros2'\n"
        "                or fullname.startswith('webots_ros2_')):\n"
        "            raise ImportError(\n"
        "                f'Запрещён импорт Webots в проверке без Webots: {fullname}'\n"
        "            )\n"
        "        return None\n"
        "sys.meta_path.insert(0, _BlockWebots())\n",
        encoding="utf-8",
    )


def _write_webots_tripwire(directory: Path, marker: Path) -> None:
    """Создаёт оповещатель о вызове исполняемого файла webots через PATH."""
    directory.mkdir(parents=True, exist_ok=True)
    script = directory / "webots"
    script.write_text(
        "#!/bin/sh\n"
        f"echo called > '{marker}'\n"
        "exit 99\n",
        encoding="utf-8",
    )
    script.chmod(0o755)


def _assert_no_webots_in_session(
    *,
    log_text: str,
    marker: Path,
    partition: str,
    env: dict[str, str],
) -> None:
    """Проверяет отсутствие вызова и импорта Webots в реальной сессии."""
    assert not marker.exists(), "Симуляция обратилась к исполняемому файлу webots"
    offending = [
        line for line in log_text.splitlines() if WEBOTS_RUNTIME.search(line)
    ]
    assert not offending, (
        "В журнале реального запуска обнаружено обращение к Webots:\n"
        + "\n".join(offending)[:4000]
    )
    assert not any(key.upper().startswith("WEBOTS") for key in env), (
        f"Окружение сессии содержит переменные Webots: {sorted(env)}"
    )
    for pid in _marker_pids(partition):
        try:
            cmdline = (
                Path(f"/proc/{pid}/cmdline")
                .read_bytes()
                .replace(b"\0", b" ")
                .decode("utf-8", errors="replace")
            )
            environ = Path(f"/proc/{pid}/environ").read_bytes().split(b"\0")
        except (OSError, ProcessLookupError):
            continue
        assert "webots" not in cmdline.lower(), (
            f"Процесс {pid} запущен через Webots: {cmdline}"
        )
        assert not any(item.upper().startswith(b"WEBOTS") for item in environ), (
            f"Процесс {pid} унаследовал переменные Webots"
        )


# ---------------------------------------------------------------------------
# «Чистая установка»: инвентаризация и отсутствие остаточных зависимостей
# ---------------------------------------------------------------------------


def test_active_contour_has_no_webots_dependencies_or_assets() -> None:
    """Инвентаризация: в активном контуре нет Webots, его ресурсов и ветвей."""
    found_matches: list[str] = []
    for relative, path in _active_text_files():
        text = path.read_text(encoding="utf-8", errors="replace")
        for number, line in enumerate(text.splitlines(), start=1):
            if WEBOTS_TEXT.search(line) or LEGACY_NAMES.search(line):
                found_matches.append(f"{relative}:{number}: {line.strip()}")
    assert not found_matches, (
        "В активном контуре остались упоминания Webots или заменённого кода:\n"
        + "\n".join(found_matches[:120])
    )

    for relative in REMOVED_LEGACY_PATHS:
        path = REPO / relative
        assert not path.exists(), f"Старый файл или каталог Webots не удалён: {relative}"

    tracked = _tracked_files()
    legacy_tracked = [
        item
        for item in tracked
        if _is_active_path(item)
        and (
            item.endswith(".wbt")
            or "/resource/protos/" in item
            or item.endswith(("camera_spawner.py", "object_spawner.py", "camera_config.py"))
            or "__protospawner" in item
            or "webots_spawn" in item
        )
    ]
    assert not legacy_tracked, (
        f"В git ls-files активного контура остались файлы Webots: {legacy_tracked}"
    )

    for path in sorted(SRC.glob("*/package.xml")):
        root = ET.parse(path).getroot()
        deps = [
            node.text.strip()
            for tag in (
                "depend",
                "build_depend",
                "buildtool_depend",
                "exec_depend",
                "test_depend",
            )
            for node in root.findall(tag)
            if node.text
        ]
        assert not any("webots" in dep.lower() for dep in deps), (
            f"В {path.relative_to(REPO)} осталась зависимость Webots: {deps}"
        )

    for relative, path in _active_text_files():
        if path.suffix != ".py":
            continue
        tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
        for node in ast.walk(tree):
            modules: list[str] = []
            if isinstance(node, ast.Import):
                modules = [alias.name for alias in node.names]
            elif isinstance(node, ast.ImportFrom) and node.module:
                modules = [node.module]
            forbidden = [
                module
                for module in modules
                if module == "webots"
                or module.startswith("webots.")
                or module.startswith("webots_ros2")
            ]
            assert not forbidden, (
                f"Активный модуль {relative} импортирует Webots: {forbidden}"
            )


def _build_clean_ubuntu(root: Path) -> CleanWorkspace:
    """Собирает пакеты colcon в чистый префикс с отдельным HOME и release.mixin."""
    build = root / "build"
    install = root / "install"
    log = root / "log"
    workdir = root / "workdir"
    home = root / "home"
    for path in (workdir, home):
        path.mkdir(parents=True, exist_ok=True)
    mixin_dir = home / ".colcon" / "mixin" / "default"
    mixin_dir.mkdir(parents=True, exist_ok=True)
    (mixin_dir / "release.mixin").write_text(
        '{"build": {"release": {"cmake-args": ["-DCMAKE_BUILD_TYPE=Release"]}}}\n',
        encoding="utf-8",
    )
    env = _clean_env(home)
    env["COLCON_DEFAULTS_FILE"] = str(REPO / "colcon_defaults.yaml")
    env["COLCON_HOME"] = str(home / ".colcon")
    command = (
        "set -e\n"
        "source /opt/ros/jazzy/setup.bash\n"
        f"colcon --log-base {shlex.quote(str(log))} build "
        f"--packages-select {' '.join(PROJECT_PACKAGES)} "
        f"--build-base {shlex.quote(str(build))} "
        f"--install-base {shlex.quote(str(install))} "
        "--mixin release --event-handlers console_direct-"
    )
    result = _run(
        ["bash", "--noprofile", "--norc", "-c", command],
        cwd=REPO,
        env=env,
        timeout=600.0,
    )
    assert result.returncode == 0, (
        "Чистая сборка выбранных пакетов на Ubuntu не удалась.\n"
        f"stdout:\n{result.stdout[-6000:]}\nstderr:\n{result.stderr[-4000:]}"
    )
    assert (install / "setup.bash").is_file(), "colcon не создал setup.bash в чистом префиксе"
    return CleanWorkspace(
        root=root,
        install=install,
        build=build,
        log=log,
        workdir=workdir,
        home=home,
    )


@pytest.fixture(scope="session")
def clean_workspace(tmp_path_factory: pytest.TempPathFactory) -> CleanWorkspace:
    """Создаёт чистый локальный префикс сборки один раз на сеанс."""
    root = tmp_path_factory.mktemp("stage18_clean_ubuntu")
    return _build_clean_ubuntu(root)


class _LocalSimulation:
    """Реальный локальный запуск iiwa.launch.py из чистого префикса."""

    def __init__(
        self,
        ws: CleanWorkspace,
        setting: Path,
        *,
        name: str,
        workdir: Path,
    ) -> None:
        self.ws = ws
        self.setting = setting
        self.workdir = workdir
        self.workdir.mkdir(parents=True, exist_ok=True)
        self.home = self.workdir / "home"
        self.home.mkdir(parents=True, exist_ok=True)
        self.log_path = self.workdir / f"{name}.log"
        self.marker = self.workdir / f"{name}-webots-called"
        self.guard_dir = self.workdir / "import_guard"
        _write_import_guard(self.guard_dir)
        tripwire_dir = self.workdir / "tripwire_bin"
        _write_webots_tripwire(tripwire_dir, self.marker)
        suffix = uuid.uuid4().hex[:10]
        self.partition = f"iiwa7_stage18_local_{name}_{suffix}"
        public_domain = 60 + (uuid.uuid4().int % 60)
        drive_domain = (public_domain + 116) % 232
        self.env = _clean_env(self.home)
        self.env.update(
            {
                "ROS_DOMAIN_ID": str(public_domain),
                "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
                "GZ_PARTITION": self.partition,
                "ROS_LOG_DIR": str(self.workdir / "ros_logs"),
                "ROS_HOME": str(self.workdir / "ros_home"),
                "TMPDIR": str(self.workdir / "tmp"),
                "QT_QPA_PLATFORM": "offscreen",
            }
        )
        Path(self.env["TMPDIR"]).mkdir(parents=True, exist_ok=True)
        Path(self.env["ROS_LOG_DIR"]).mkdir(parents=True, exist_ok=True)
        script = (
            "set -e\n"
            "source /opt/ros/jazzy/setup.bash\n"
            f"source {shlex.quote(str(ws.install / 'setup.bash'))}\n"
            f"export PYTHONPATH={shlex.quote(str(self.guard_dir))}:\"${{PYTHONPATH:-}}\"\n"
            f"export PATH={shlex.quote(str(tripwire_dir))}:\"$PATH\"\n"
            "exec ros2 launch iiwa_bringup iiwa.launch.py "
            f"setting:={shlex.quote(str(setting))} "
            "runtime_mode:=simulation runtime_backend:=local runtime_viewer:=headless "
            "rviz:=false simulation_timeout:=45 motion_manager:=true "
            f"motion_drive_domain:={drive_domain}\n"
        )
        self._handle = open(self.log_path, "w", encoding="utf-8")
        self.proc = subprocess.Popen(
            ["bash", "--noprofile", "--norc", "-c", script],
            cwd=str(self.workdir),
            env=self.env,
            stdin=subprocess.DEVNULL,
            stdout=self._handle,
            stderr=subprocess.STDOUT,
            start_new_session=True,
            text=True,
            encoding="utf-8",
            errors="replace",
        )

    def log_text(self) -> str:
        """Возвращает накопленный журнал запуска."""
        try:
            return self.log_path.read_text(encoding="utf-8", errors="replace")
        except FileNotFoundError:
            return ""

    def wait_ready(self, timeout: float = 100.0) -> str:
        """Ждёт события готовности Gazebo в журнале реального запуска."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            text = self.log_text()
            if READY_MARKER in text:
                return text
            if self.proc.poll() is not None:
                raise AssertionError(
                    "Локальный запуск завершился до готовности "
                    f"(код {self.proc.returncode}).\nЖурнал:\n{text[-7000:]}"
                )
            time.sleep(0.15)
        raise AssertionError(
            f"Локальный запуск не подтвердил готовность за {timeout:.0f} с.\n"
            f"Журнал:\n{self.log_text()[-7000:]}"
        )

    def stop(self) -> list[int]:
        """Останавливает группу процессов SIGINT и возвращает оставшиеся PID."""
        if self.proc.poll() is None:
            try:
                os.killpg(self.proc.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                self.proc.wait(timeout=12.0)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(self.proc.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
                try:
                    self.proc.wait(timeout=4.0)
                except subprocess.TimeoutExpired:
                    try:
                        os.killpg(self.proc.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                    self.proc.wait(timeout=5.0)
        try:
            self._handle.close()
        except Exception:
            pass
        return _wait_no_marker_pids(self.partition)


def _assert_clean_prefix_has_no_legacy_assets(ws: CleanWorkspace) -> None:
    """Проверяет, что в чистом префиксе нет старых ресурсов и точек входа."""
    description_share = ws.install / "iiwa_description" / "share" / "iiwa_description"
    assert description_share.is_dir(), f"Нет share iiwa_description: {description_share}"
    for world in ("workspace", "empty"):
        assert (description_share / "gazebo" / "worlds" / f"{world}.sdf").is_file()
    assert not (description_share / "worlds").exists(), (
        "В установленном share iiwa_description остался каталог worlds Webots"
    )
    assert not (description_share / "resource" / "protos").exists(), (
        "В установленном share iiwa_description остались PROTO-ресурсы Webots"
    )
    assert not list(description_share.rglob("*.wbt")), (
        "В установленном share iiwa_description остались миры .wbt"
    )
    assert not list(description_share.rglob("*.proto")), (
        "В установленном share iiwa_description остались файлы .proto"
    )
    assert not list(ws.install.rglob("*camera_spawner*")), (
        "В чистом префиксе установлена точка входа camera_spawner"
    )
    assert not list(ws.install.rglob("*object_spawner*")), (
        "В чистом префиксе установлена точка входа object_spawner"
    )
    assert not list(ws.install.rglob("camera_config.py")), (
        "В чистом префиксе установлен старый модуль camera_config"
    )
    assert list(ws.install.rglob("camera_profile.py")), (
        "В чистом префиксе не установлен профильный модуль камер Gazebo"
    )
    bringup_launch = (
        ws.install / "iiwa_bringup" / "share" / "iiwa_bringup" / "launch"
    )
    launches = {
        path.relative_to(bringup_launch).as_posix()
        for path in bringup_launch.rglob("*.launch.py")
    }
    assert launches == {
        "iiwa.launch.py",
        "supported/controllers.launch.py",
    }, f"Неожиданный набор установленных launch-файлов: {sorted(launches)}"
    assert not list(bringup_launch.rglob("*protospawner*")), (
        "В установленный share попал __protospawner"
    )
    assert not [path for path in ws.install.rglob("*") if "webots" in path.name.lower()], (
        "В чистом префиксе установлены файлы с именем Webots"
    )


def test_clean_prefix_installed_assets_resolve_without_source_tree(
    clean_workspace: CleanWorkspace,
) -> None:
    """Чистый префикс не содержит старых ресурсов и разрешает pkg:// из share."""
    ws = clean_workspace
    _assert_clean_prefix_has_no_legacy_assets(ws)
    code = r"""
import json
import pathlib
from ament_index_python.packages import get_package_share_directory
from iiwa_utils import setting_loader

shares = {
    name: pathlib.Path(get_package_share_directory(name))
    for name in (
        "iiwa_bringup",
        "iiwa_config",
        "iiwa_description",
        "iiwa_msgs",
        "iiwa_planning",
        "iiwa_simulation",
        "iiwa_utils",
        "iiwa_visualization",
        "iiwa_web",
    )
}
settings = setting_loader.build_settings(
    str(shares["iiwa_config"] / "config" / "setting.yaml"), check_files=True
)
resolved = {
    "description": settings.robot.description,
    "world": settings.digital_twin.gazebo.world,
    "rviz": settings.digital_twin.rviz.config,
    "controller_path": settings.controller.controller_path,
    "srdf": settings.controller.moveit.srdf,
    "endpoints": settings.web.endpoints,
    "joint_limits": settings.web.joint_limits,
}
print(json.dumps({
    "shares": {k: str(v) for k, v in shares.items()},
    "resolved": resolved,
    "camera_count": len(settings.digital_twin.gazebo.cameras),
}, ensure_ascii=False))
"""
    script = (
        "set -e\n"
        "source /opt/ros/jazzy/setup.bash\n"
        f"source {shlex.quote(str(ws.install / 'setup.bash'))}\n"
        "python3 - <<'PY'\n"
        f"{code}\n"
        "PY\n"
    )
    result = _run(
        ["bash", "--noprofile", "--norc", "-c", script],
        cwd=ws.workdir,
        env=_clean_env(ws.home),
        timeout=120.0,
    )
    assert result.returncode == 0, (
        "Проверка установленного чистого префикса завершилась ошибкой.\n"
        f"stdout:\n{result.stdout}\nstderr:\n{result.stderr}"
    )
    data = json.loads(result.stdout.strip().splitlines()[-1])
    install_root = ws.install.resolve()
    source_root = SRC.resolve()
    shares = {name: Path(path).resolve() for name, path in data["shares"].items()}
    for package, share in shares.items():
        assert share.is_dir(), f"Нет share пакета {package}: {share}"
        assert share.is_relative_to(install_root), f"{package} разрешён вне чистого префикса: {share}"
        assert not share.is_relative_to(source_root), f"{package} разрешён из исходного дерева: {share}"
    for key, value in data["resolved"].items():
        path = Path(value).resolve()
        assert path.exists(), f"Настройка '{key}' указывает на отсутствующий ресурс: {path}"
        assert path.is_relative_to(install_root), (
            f"Настройка '{key}' разрешилась вне чистого префикса: {path}"
        )
    assert data["camera_count"] == 2, data


@pytest.mark.parametrize("world", ["workspace", "empty"])
def test_clean_ubuntu_workspace_and_empty_start_without_webots(
    clean_workspace: CleanWorkspace,
    tmp_path: Path,
    world: str,
) -> None:
    """Чистая сборка Ubuntu: workspace и empty работают без Webots."""
    ws = clean_workspace
    _assert_clean_prefix_has_no_legacy_assets(ws)
    web_port = _free_port()
    profile = ws.install / "iiwa_config" / "share" / "iiwa_config" / "config" / "setting.yaml"
    setting = _write_setting(
        profile, tmp_path / f"{world}-setting.yaml", world=world, web_port=web_port
    )
    session = _LocalSimulation(
        ws, setting, name=f"ubuntu-{world}", workdir=tmp_path / "session"
    )
    api = harness.ApiServer(web_port)
    try:
        log = session.wait_ready(timeout=100.0)
        summary = _check_world_sensors_and_planners(api, world=world)
        _assert_no_webots_in_session(
            log_text=session.log_text(),
            marker=session.marker,
            partition=session.partition,
            env=session.env,
        )
        assert READY_MARKER in log
        assert summary["world"] == world
    finally:
        api.close()
        remaining = session.stop()
        assert not remaining, (
            f"После остановки локального запуска {world} остались процессы: {remaining}"
        )


# ---------------------------------------------------------------------------
# «Чистая установка»: Docker
# ---------------------------------------------------------------------------


def _docker(args: list[str], *, timeout: float = 300.0) -> subprocess.CompletedProcess[str]:
    """Запускает команду docker и возвращает результат."""
    return _run(["docker", *args], timeout=timeout)


def _docker_build(
    *,
    tag: str,
    dockerfile: Path,
    context: Path,
    build_args: dict[str, str],
    timeout: float = 1800.0,
) -> None:
    """Собирает один образ Docker и проверяет успешный код возврата."""
    args = ["build", "-t", tag, "-f", str(dockerfile)]
    for key, value in build_args.items():
        args += ["--build-arg", f"{key}={value}"]
    args.append(str(context))
    result = _docker(args, timeout=timeout)
    assert result.returncode == 0, (
        f"Сборка Docker-образа {tag} не удалась.\n"
        f"stdout:\n{result.stdout[-5000:]}\nstderr:\n{result.stderr[-5000:]}"
    )


@pytest.fixture(scope="session")
def docker_images(tmp_path_factory: pytest.TempPathFactory) -> DockerImages:
    """Собирает чистую цепочку Ubuntu 24.04 → ros-core → ros-base → lwc → Gazebo."""
    assert shutil.which("docker"), "Для чистой установки в Docker нужен docker"
    prefix = f"lwc-webots-free-{os.getpid()}-{uuid.uuid4().hex[:8]}"
    revision = _git_revision()
    version = _project_version()
    tags = {
        "ros_core": f"{prefix}:ros-core-jazzy",
        "ros_base": f"{prefix}:ros-base-jazzy",
        "lwc": f"{prefix}:lwc-jazzy",
        "sim": f"{prefix}:lwc-gazebo-jazzy",
    }
    common = {"REVISION": revision, "VERSION": version, "BUILD_TYPE": "release"}
    try:
        _docker_build(
            tag=tags["ros_core"],
            dockerfile=REPO / "docker" / "jazzy" / "ros-core" / "Dockerfile",
            context=REPO / "docker" / "jazzy" / "ros-core",
            build_args=common,
        )
        _docker_build(
            tag=tags["ros_base"],
            dockerfile=REPO / "docker" / "jazzy" / "ros-base" / "Dockerfile",
            context=REPO / "docker" / "jazzy" / "ros-base",
            build_args={**common, "IMAGE": tags["ros_core"]},
        )
        _docker_build(
            tag=tags["lwc"],
            dockerfile=REPO / "docker" / "jazzy" / "lwc" / "Dockerfile",
            context=REPO,
            build_args={**common, "IMAGE": tags["ros_base"]},
        )
        _docker_build(
            tag=tags["sim"],
            dockerfile=REPO / "docker" / "jazzy" / "lwc-gazebo" / "Dockerfile",
            context=REPO,
            build_args={**common, "IMAGE": tags["lwc"]},
        )
        for name, tag in tags.items():
            inspect = _docker(
                ["image", "inspect", "--format", "{{json .Config.Labels}}", tag],
                timeout=30.0,
            )
            assert inspect.returncode == 0, f"Образ {name} не найден: {inspect.stderr}"
            labels = json.loads(inspect.stdout.strip() or "{}")
            assert labels.get("org.opencontainers.image.revision") == revision, labels
            assert labels.get("org.opencontainers.image.version") == version, labels
        images = DockerImages(prefix=prefix, revision=revision, version=version, **tags)
        yield images
    finally:
        for key in ("sim", "lwc", "ros_base", "ros_core"):
            _docker(["rmi", "-f", tags[key]], timeout=120.0)


def _check_docker_image_has_no_webots(ref: str) -> None:
    """Проверяет, что симуляционный образ не содержит Webots и его пакетов."""
    probe = (
        "set -e\n"
        "test ! -e /usr/local/webots\n"
        "test ! -e /usr/local/bin/webots\n"
        "! command -v webots >/dev/null 2>&1\n"
        "if ros2 pkg list 2>/dev/null | grep -qi webots; then exit 1; fi\n"
        "python3 - <<'PY'\n"
        "import importlib.util, shutil\n"
        "for name in ('webots_ros2', 'webots_ros2_driver', 'webots_ros2_msgs'):\n"
        "    assert importlib.util.find_spec(name) is None, name\n"
        "assert shutil.which('webots') is None\n"
        "PY\n"
        "echo no-webots-ok\n"
    )
    result = _docker(
        ["run", "--rm", "--entrypoint", "bash", ref, "-lc", probe],
        timeout=120.0,
    )
    assert result.returncode == 0, (
        "В Docker-образе остались Webots или его пакеты.\n"
        f"stdout:\n{result.stdout}\nstderr:\n{result.stderr}"
    )
    assert "no-webots-ok" in result.stdout


class _DockerSimulation:
    """Реальный запуск iiwa.launch.py внутри чистого Docker-образа."""

    def __init__(
        self,
        image: str,
        setting: Path,
        *,
        name: str,
        host_port: int,
    ) -> None:
        self.image = image
        self.name = name
        self.host_port = int(host_port)
        self.container = f"lwc-webots-free-{name}-{uuid.uuid4().hex[:8]}"
        suffix = uuid.uuid4().hex[:10]
        self.partition = f"iiwa7_stage18_docker_{name}_{suffix}"
        public_domain = 120 + (uuid.uuid4().int % 50)
        drive_domain = (public_domain + 116) % 232
        inner_script = (
            "set -e\n"
            "source /opt/ros/jazzy/setup.bash\n"
            "source /ros2_ws/install/setup.bash\n"
            "exec ros2 launch iiwa_bringup iiwa.launch.py "
            "setting:=/ros2_ws/webots-free-setting.yaml "
            "runtime_mode:=simulation runtime_backend:=local runtime_viewer:=headless "
            "rviz:=false simulation_timeout:=45 motion_manager:=true "
            f"motion_drive_domain:={drive_domain}\n"
        )
        args = [
            "run",
            "-d",
            "--rm",
            "--name",
            self.container,
            "--label",
            "cobot.test=stage18-webots-free",
            "--shm-size",
            "512m",
            "-p",
            f"127.0.0.1:{self.host_port}:{self.host_port}",
            "-v",
            f"{setting}:/ros2_ws/webots-free-setting.yaml:ro",
            "-e",
            f"ROS_DOMAIN_ID={public_domain}",
            "-e",
            "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST",
            "-e",
            f"GZ_PARTITION={self.partition}",
            "-e",
            "LIBGL_ALWAYS_SOFTWARE=1",
            "-e",
            "GALLIUM_DRIVER=llvmpipe",
            "-e",
            "QT_QPA_PLATFORM=offscreen",
            image,
            "bash",
            "-c",
            inner_script,
        ]
        result = _docker(args, timeout=120.0)
        assert result.returncode == 0, (
            f"Не удалось запустить контейнер {self.container}.\n"
            f"stdout:\n{result.stdout}\nstderr:\n{result.stderr}"
        )

    def log_text(self) -> str:
        """Возвращает журнал контейнера."""
        result = _docker(["logs", self.container], timeout=30.0)
        return result.stdout + "\n" + result.stderr

    def is_running(self) -> bool:
        """Проверяет, что контейнер ещё выполняется."""
        result = _docker(
            ["inspect", "--format", "{{.State.Running}}", self.container],
            timeout=30.0,
        )
        return result.returncode == 0 and result.stdout.strip() == "true"

    def wait_ready(self, timeout: float = 130.0) -> str:
        """Ждёт события готовности Gazebo в журнале контейнера."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            text = self.log_text()
            if READY_MARKER in text:
                return text
            if not self.is_running():
                raise AssertionError(
                    f"Контейнер {self.container} завершился до готовности.\n"
                    f"Журнал:\n{text[-7000:]}"
                )
            time.sleep(0.25)
        raise AssertionError(
            f"Контейнер {self.container} не подтвердил готовность за {timeout:.0f} с.\n"
            f"Журнал:\n{self.log_text()[-7000:]}"
        )

    def stop(self) -> list[int]:
        """Останавливает только собственный контейнер по SIGINT и удаляет его."""
        result = _docker(
            ["stop", "--signal=SIGINT", "-t", "15", self.container],
            timeout=60.0,
        )
        if result.returncode != 0:
            _docker(["rm", "-f", self.container], timeout=60.0)
        deadline = time.monotonic() + 20.0
        while time.monotonic() < deadline:
            check = _docker(
                ["inspect", "--format", "{{.Id}}", self.container],
                timeout=20.0,
            )
            if check.returncode != 0:
                break
            time.sleep(0.2)
        else:
            _docker(["rm", "-f", self.container], timeout=30.0)
        return _wait_no_marker_pids(self.partition)


@pytest.mark.parametrize("world", ["workspace", "empty"])
def test_clean_docker_workspace_and_empty_start_without_webots(
    docker_images: DockerImages,
    tmp_path: Path,
    world: str,
) -> None:
    """Чистая сборка в Docker: workspace и empty работают без Webots."""
    _check_docker_image_has_no_webots(docker_images.sim)
    web_port = _free_port()
    profile = SRC / "iiwa_config" / "config" / "setting.yaml"
    setting = _write_setting(
        profile, tmp_path / f"{world}-setting.yaml", world=world, web_port=web_port
    )
    session = _DockerSimulation(
        docker_images.sim,
        setting,
        name=world,
        host_port=web_port,
    )
    api = harness.ApiServer(web_port)
    try:
        log = session.wait_ready(timeout=130.0)
        summary = _check_world_sensors_and_planners(api, world=world)
        _assert_no_webots_in_session(
            log_text=session.log_text(),
            marker=tmp_path / "webots-called",
            partition=session.partition,
            env={"ROS_DOMAIN_ID": "test", "GZ_PARTITION": session.partition},
        )
        assert READY_MARKER in log
        assert summary["world"] == world
        inspect = _docker(
            ["inspect", "--format", "{{json .Config.Env}}", session.container],
            timeout=30.0,
        )
        assert inspect.returncode == 0, inspect.stderr
        env_items = json.loads(inspect.stdout.strip() or "[]")
        assert not any(str(item).upper().startswith("WEBOTS") for item in env_items), (
            f"В контейнере заданы переменные Webots: {env_items}"
        )
    finally:
        api.close()
        remaining = session.stop()
        assert not remaining, (
            f"После остановки контейнера {world} остались процессы: {remaining}"
        )
        deadline = time.monotonic() + 10.0
        while not _port_is_free(web_port) and time.monotonic() < deadline:
            time.sleep(0.2)
        assert _port_is_free(web_port), f"Порт {web_port} не освобождён после остановки"


# ---------------------------------------------------------------------------
# «Охраняемые области»
# ---------------------------------------------------------------------------


def test_protected_trees_match_reference_and_all_resource_links_resolve(
    clean_workspace: CleanWorkspace,
) -> None:
    """Защищённые деревья идентичны db2751b, оставшиеся ссылки разрешаются."""
    ws = clean_workspace
    diff = _run(
        ["git", "diff", "--exit-code", REF_REV, "--", *PROTECTED_PATHS],
        timeout=60.0,
    )
    assert diff.returncode == 0, (
        "Защищённые каталоги отличаются от исходного коммита db2751b:\n"
        f"{diff.stdout[:6000]}\n{diff.stderr[:2000]}"
    )
    status = _run(
        [
            "git",
            "status",
            "--porcelain",
            "--untracked-files=all",
            "--",
            *PROTECTED_PATHS,
        ],
        timeout=60.0,
    )
    assert status.returncode == 0, status.stderr
    assert not status.stdout.strip(), (
        "В защищённых каталогах есть изменённые или неотслеживаемые файлы:\n"
        f"{status.stdout[:4000]}"
    )
    docs_diff = _run(
        ["git", "diff", "--exit-code", REF_REV, "--", ".github/workflows/docs.yml"],
        timeout=30.0,
    )
    assert docs_diff.returncode == 0, (
        "Существующий workflow документации .github/workflows/docs.yml изменён:\n"
        f"{docs_diff.stdout[:2000]}"
    )

    unresolved: list[str] = []
    checked_links = 0
    pkg_re = re.compile(
        r"pkg://([A-Za-z0-9_]+)(?:/([A-Za-z0-9_./-]*[A-Za-z0-9_/-]))?"
    )
    find_re = re.compile(r"\$\(find ([A-Za-z0-9_]+)\)([A-Za-z0-9_./-]*)")
    package_re = re.compile(
        r"package://([A-Za-z0-9_]+)/([A-Za-z0-9_./-]*[A-Za-z0-9_/-])"
    )
    for relative, path in _active_text_files():
        text = path.read_text(encoding="utf-8", errors="replace")
        for match in pkg_re.finditer(text):
            package, suffix = match.group(1), match.group(2)
            base = SRC / package
            if not base.is_dir():
                unresolved.append(f"{relative}: неизвестный пакет pkg://{package}")
                continue
            target = base / suffix if suffix else base
            checked_links += 1
            if not target.exists():
                unresolved.append(
                    f"{relative}: битая ссылка pkg://{package}/{suffix or ''} -> {target}"
                )
        for match in find_re.finditer(text):
            package, suffix = match.group(1), match.group(2) or ""
            base = SRC / package
            if not base.is_dir():
                unresolved.append(f"{relative}: неизвестный пакет $(find {package})")
                continue
            target = base / suffix.lstrip("/") if suffix else base
            checked_links += 1
            if not target.exists():
                unresolved.append(
                    f"{relative}: битая ссылка $(find {package}){suffix} -> {target}"
                )
        for match in package_re.finditer(text):
            if "..." in match.group(0):
                continue
            package, suffix = match.group(1), match.group(2)
            base = SRC / package
            if not base.is_dir():
                unresolved.append(f"{relative}: неизвестный пакет package://{package}")
                continue
            target = base / suffix
            checked_links += 1
            if not target.exists():
                unresolved.append(
                    f"{relative}: битая ссылка package://{package}/{suffix} -> {target}"
                )

    # Dockerfile: каждая COPY-ссылка разрешается в контексте своей сборки.
    dockerfiles = sorted((REPO / "docker").rglob("Dockerfile"))
    assert dockerfiles, "Не найдены Dockerfile проекта"
    for dockerfile in dockerfiles:
        context = (
            REPO
            if "lwc" in dockerfile.parent.name or "lwc-gazebo" in dockerfile.parent.name
            else dockerfile.parent
        )
        if dockerfile.parent.name in ("lwc", "lwc-gazebo"):
            context = REPO
        for raw_line in dockerfile.read_text(encoding="utf-8").splitlines():
            line = raw_line.strip()
            if not line.upper().startswith("COPY "):
                continue
            tokens = shlex.split(line)[1:]
            while tokens and tokens[0].startswith("--"):
                tokens.pop(0)
            assert len(tokens) >= 2, f"Некорректная инструкция COPY в {dockerfile}: {line}"
            for source in tokens[:-1]:
                target = context / source
                checked_links += 1
                if not target.exists():
                    unresolved.append(
                        f"{dockerfile.relative_to(REPO)}: COPY ссылается на отсутствующий "
                        f"{source} ({target})"
                    )

    # Xacro-ссылки разрешаются и после рендера установленным xacro из чистого префикса.
    installed_description = (
        ws.install / "iiwa_description" / "share" / "iiwa_description"
    )
    installed_config = ws.install / "iiwa_config" / "share" / "iiwa_config" / "config"
    xacro_script = (
        "set -e\n"
        "source /opt/ros/jazzy/setup.bash\n"
        f"source {shlex.quote(str(ws.install / 'setup.bash'))}\n"
        "exec xacro "
        f"{shlex.quote(str(installed_description / 'urdf' / 'iiwa7.urdf.xacro'))} "
        "simulate:=true "
        "initial_positions_file:="
        f"{shlex.quote(str(installed_config / 'moveit' / 'initial_positions.yaml'))} "
        "controller_config:="
        f"{shlex.quote(str(installed_config / 'moveit' / 'iiwa_controller.yaml'))}\n"
    )
    xacro_result = _run(
        ["bash", "--noprofile", "--norc", "-c", xacro_script],
        cwd=ws.workdir,
        env=_clean_env(ws.home),
        timeout=60.0,
    )
    assert xacro_result.returncode == 0, (
        "Рендер установленным xacro завершился ошибкой:\n"
        f"{xacro_result.stderr[-4000:]}"
    )
    rendered = xacro_result.stdout
    for match in re.finditer(r'filename="package://([^"]+)"', rendered):
        package, suffix = match.group(1).split("/", 1)
        checked_links += 1
        if package == "iiwa_description":
            target = installed_description / suffix
        else:
            target = ws.install / package / "share" / package / suffix
        if not target.is_file():
            unresolved.append(
                f"URDF после Xacro ссылается на отсутствующий меш: {match.group(1)}"
            )

    # CLI-ссылки на сценарии и конфигурации разрешаются в исходном дереве.
    cli_targets = [
        REPO / "scripts" / "setup_ros2_desktop.sh",
        REPO / "scripts" / "setup_ros2_ros_base.sh",
        REPO / "src" / "iiwa_config" / "config" / "visualization.yaml",
        REPO / "src" / "iiwa_config" / "config" / "tools.yaml",
        REPO / "src" / "iiwa_config" / "config" / "moveit" / "iiwa7.srdf",
        REPO / "src" / "iiwa_description" / "urdf" / "tools" / "tool_active.xacro",
        REPO / "cobot-setting.yaml",
    ]
    for target in cli_targets:
        checked_links += 1
        if not target.is_file():
            unresolved.append(f"CLI-ссылка указывает на отсутствующий файл: {target}")

    assert not unresolved, (
        "Обнаружены неразрешимые ссылки на ресурсы:\n" + "\n".join(unresolved[:120])
    )
    assert checked_links >= 80, f"Проверено слишком мало ссылок на ресурсы: {checked_links}"
