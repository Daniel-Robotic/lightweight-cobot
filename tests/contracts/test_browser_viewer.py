"""Контрактные тесты этапа 13: интерактивная сцена в браузере.

Проверяются три требования спецификации browser-viewer на реальном
изолированном стенде: Gazebo Harmonic, сервер iiwa_web /api/v1, локальный
клиент iiwa_visualization с Gzweb SceneManager и WebSocket gz-launch,
настоящий браузер Chrome без DISPLAY сервера.

Сценарии:
- «Обзор»: живой трёхмерный мир с вращением, панорамированием и
  масштабированием без дисплея; стол, робот и инструмент patron загружены;
  поза робота обновляется без перезагрузки страницы и сверяется с TF на двух
  положениях; отдельно проверяется минимальная сцена empty.sdf с patron.
- «Интерактивность»: пауза, продолжение, шаг, сброс и скорость идут через
  /api/v1/simulation; выбранный разрешённый объект перемещается мышью, новая
  поза подтверждается Gazebo и Planning Scene с проверкой ревизии/эпохи, а
  закреплённое основание и робот недоступны для перетаскивания.
- «Наблюдение»: оба RGB-D потока, глубины, облака точек, CameraInfo и позы
  камер; панель времени; предпросмотр траектории/плана до исполнения без
  команд движения манипулятора; при потере связи показан разрыв, данные
  помечены устаревшими, восстановление запрашивает новый снимок и не
  повторяет мутации.
- Дополнительно проверяются локальная установка ресурсов, русские подписи,
  запрет управляющих операций на мосту чтения сцены и разбор
  setting.yaml.
"""

from __future__ import annotations

import base64
import json
import math
import os
import re
import signal
import socket
import subprocess
import time
import uuid
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Optional

import httpx
import pytest
import yaml
from websockets.exceptions import ConnectionClosed
from websockets.sync.client import connect as ws_connect


REPO = Path(__file__).resolve().parents[2]
SRC = REPO / "src"
CYRILLIC = re.compile(r"[А-Яа-яЁё]")
READY_MARKER = "Готовность симуляции Gazebo подтверждена"
PACKAGES = [
    "iiwa_msgs",
    "iiwa_config",
    "iiwa_description",
    "iiwa_utils",
    "iiwa_planning",
    "iiwa_web",
    "iiwa_simulation",
    "iiwa_bringup",
    "iiwa_visualization",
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
    assert "DISPLAY" not in env, "Браузерные проверки этапа 13 должны идти без DISPLAY"
    return env


def _colcon_build(
    root: Path,
    packages: list[str],
    *,
    timeout: int = 900,
) -> InstalledWorkspace:
    """Собирает пакеты colcon в отдельный префикс при отсутствии установки."""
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
            f"stdout:\n{result.stdout[-4000:]}\nstderr:\n{result.stderr[-4000:]}"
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
    """Использует штатный install или собирает пакеты во временный префикс."""
    root = tmp_path_factory.mktemp("browser_viewer_ws")
    build = root / "build"
    install = root / "install"
    log = root / "log"
    workdir = root / "workdir"
    home = root / "home"
    workdir.mkdir()
    home.mkdir()

    workspace_install = REPO / "install"
    required = [
        workspace_install / "setup.bash",
        workspace_install
        / "iiwa_visualization"
        / "lib"
        / "iiwa_visualization"
        / "iiwa_visualization_server",
        workspace_install
        / "iiwa_visualization"
        / "share"
        / "iiwa_visualization"
        / "web"
        / "app.js",
        workspace_install
        / "iiwa_config"
        / "share"
        / "iiwa_config"
        / "config"
        / "setting.yaml",
        workspace_install
        / "iiwa_bringup"
        / "share"
        / "iiwa_bringup"
        / "launch"
        / "iiwa.launch.py",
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

    # Явная контрактная причина вместо невнятного отказа colcon.
    expected_sources = [
        SRC / "iiwa_visualization" / "setup.py",
        SRC / "iiwa_visualization" / "iiwa_visualization" / "server.py",
        SRC / "iiwa_visualization" / "iiwa_visualization" / "web" / "app.js",
        REPO / "cobot-setting.yaml",
    ]
    missing = [str(path) for path in expected_sources if not path.is_file()]
    if missing:
        raise AssertionError(
            "Не реализованы ресурсы этапа 13 (iiwa_visualization/конфигурация): "
            + ", ".join(missing)
        )
    return _colcon_build(root, PACKAGES)


@dataclass(frozen=True)
class GzLaunchPackage:
    """Каталог официального пакета gz-launch (плагин websocket_server)."""

    root: Path
    executable: Path
    plugin_dir: Path
    version: str


def _gz_launch_from_root(root: Path) -> Optional[GzLaunchPackage]:
    """Проверяет структуру распакованного gz_launch_vendor."""
    executable = root / "lib" / "gz" / "launch7" / "gz-launch"
    plugin_dir = root / "lib" / "gz-launch-7" / "plugins"
    if not executable.is_file() or not (plugin_dir / "libgz-launch-websocket-server.so").is_file():
        return None
    version = "7.1.2"
    for candidate in (
        root.parents[2] / "share" / "gz_launch_vendor" / "package.xml"
        if len(root.parents) > 3
        else None,
        Path("/opt/ros/jazzy/share/gz_launch_vendor/package.xml"),
    ):
        if candidate and candidate.is_file():
            text = candidate.read_text(encoding="utf-8", errors="replace")
            match = re.search(r"<version>([^<]+)</version>", text)
            if match:
                version = match.group(1).strip()
                break
    return GzLaunchPackage(
        root=root, executable=executable, plugin_dir=plugin_dir, version=version
    )


@pytest.fixture(scope="session")
def gz_launch_package(tmp_path_factory: pytest.TempPathFactory) -> GzLaunchPackage:
    """Находит установленный gz_launch_vendor или извлекает официальный deb."""
    env_root = os.environ.get("IIWA_GZ_LAUNCH_ROOT", "").strip()
    candidates = [Path(env_root)] if env_root else []
    candidates.append(Path("/opt/ros/jazzy/opt/gz_launch_vendor"))
    for candidate in candidates:
        package = _gz_launch_from_root(candidate)
        if package is not None:
            return package

    tmp = tmp_path_factory.mktemp("gz_launch_vendor_download")
    download = subprocess.run(
        ["apt-get", "download", "ros-jazzy-gz-launch-vendor"],
        cwd=tmp,
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=120,
    )
    if download.returncode != 0:
        raise AssertionError(
            "Не удалось получить официальный ros-jazzy-gz-launch-vendor для "
            "проверки совместимости Gzweb (установите пакет или задайте "
            "IIWA_GZ_LAUNCH_ROOT).\n"
            f"stdout:\n{download.stdout}\nstderr:\n{download.stderr}"
        )
    debs = sorted(tmp.glob("ros-jazzy-gz-launch-vendor_*.deb"))
    assert debs, "apt-get download не создал deb-пакет gz-launch-vendor"
    extract = tmp / "extract"
    extracted = subprocess.run(
        ["dpkg-deb", "-x", str(debs[0]), str(extract)],
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=120,
    )
    assert extracted.returncode == 0, f"dpkg-deb -x не выполнен: {extracted.stderr}"
    root = extract / "opt" / "ros" / "jazzy" / "opt" / "gz_launch_vendor"
    package = _gz_launch_from_root(root)
    assert package is not None, f"В распакованном пакете нет плагина websocket: {root}"
    return package


def _free_port() -> int:
    """Возвращает свободный TCP-порт на 127.0.0.1."""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return int(sock.getsockname()[1])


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


def _wait_no_marker_pids(partition: str, timeout: float = 8.0) -> list[int]:
    """Дожидается завершения процессов сессии и добивает оставшиеся."""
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


def _terminate_process_group(proc: subprocess.Popen, handle=None, timeout: float = 6.0) -> None:
    """Корректно завершает группу процессов, затем принудительно."""
    if proc.poll() is None:
        try:
            os.killpg(proc.pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
        try:
            proc.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            try:
                proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                pass
    if handle is not None:
        try:
            handle.close()
        except Exception:
            pass


def _installed_setting(ws: InstalledWorkspace) -> Path:
    path = ws.install / "iiwa_config" / "share" / "iiwa_config" / "config" / "setting.yaml"
    assert path.is_file(), f"В установленном share нет профиля настроек: {path}"
    return path


def _write_setting(
    ws: InstalledWorkspace,
    target: Path,
    *,
    world: Optional[str] = None,
    cameras: Optional[list[dict]] = None,
    web_enabled: bool = False,
    web_port: Optional[int] = None,
    web_host: str = "127.0.0.1",
) -> Path:
    """Создаёт корневой файл настроек для браузерной сессии."""
    data = yaml.safe_load(_installed_setting(ws).read_text(encoding="utf-8"))
    data.pop("profile", None)
    data["foxglove"]["enabled"] = False
    data["web"]["enabled"] = bool(web_enabled)
    data["web"]["host"] = web_host
    if web_port is not None:
        data["web"]["port"] = int(web_port)
    if world is not None:
        data["digital_twin"]["gazebo"]["world"] = world
    if cameras is not None:
        data["digital_twin"]["gazebo"]["cameras"] = cameras
    target.write_text(yaml.safe_dump(data, allow_unicode=True), encoding="utf-8")
    return target


def _default_camera_entries() -> list[dict]:
    """Оба штатных RGB-D профиля включены вместе с облаками точек."""
    return [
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


def _bash(ws: InstalledWorkspace, env: dict[str, str], script: str, timeout: int = 40):
    """Выполняет bash-проверку в окружении установленного префикса."""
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
    timeout: int = 60,
) -> dict:
    """Выполняет Python-проверку в окружении стека и читает JSON."""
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


class LaunchSession:
    """Запущенный `ros2 launch` в собственной группе процессов."""

    def __init__(
        self,
        ws: InstalledWorkspace,
        setting: Path,
        env: dict[str, str],
        log_path: Path,
        extra_args: str = "",
        runtime_viewer: str = "headless",
    ) -> None:
        self.ws = ws
        self.setting = setting
        self.env = env
        self.log_path = log_path
        self.log_handle = open(log_path, "w", encoding="utf-8")
        command = (
            "set -e\n"
            "source /opt/ros/jazzy/setup.bash\n"
            f"source '{ws.install}/setup.bash'\n"
            "exec ros2 launch iiwa_bringup iiwa.launch.py "
            f"setting:='{setting}' runtime_mode:=simulation runtime_backend:=local "
            f"runtime_viewer:={runtime_viewer} "
            f"rviz:=false simulation_timeout:=40 {extra_args}"
        )
        self.proc = subprocess.Popen(
            ["bash", "--noprofile", "--norc", "-c", command],
            cwd=ws.workdir,
            env=env,
            stdout=self.log_handle,
            stderr=subprocess.STDOUT,
            start_new_session=True,
            text=True,
        )

    def log_text(self) -> str:
        try:
            return self.log_path.read_text(encoding="utf-8", errors="replace")
        except FileNotFoundError:
            return ""

    def wait_ready(self, timeout: float = 80.0) -> str:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            text = self.log_text()
            if READY_MARKER in text:
                return text
            if self.proc.poll() is not None:
                raise AssertionError(
                    "Запуск симуляции завершился до готовности.\n"
                    f"Код возврата: {self.proc.returncode}\nЖурнал:\n{text[-6000:]}"
                )
            time.sleep(0.25)
        raise AssertionError(
            "Симуляция не подтвердила готовность за отведённое время.\n"
            f"Журнал:\n{self.log_text()[-6000:]}"
        )

    def stop(self) -> None:
        _terminate_process_group(self.proc, self.log_handle)


class ApiServer:
    """Управляемый процесс iiwa_web_server."""

    def __init__(self, ws: InstalledWorkspace, env: dict[str, str], port: int, log_path: Path) -> None:
        self.ws = ws
        self.env = dict(env)
        self.port = int(port)
        self.base_url = f"http://127.0.0.1:{self.port}"
        self.log_path = log_path
        self.proc: Optional[subprocess.Popen] = None
        self.log_handle = None

    def start(self, timeout: float = 25.0) -> None:
        limits = (
            self.ws.install
            / "iiwa_config"
            / "share"
            / "iiwa_config"
            / "config"
            / "moveit"
            / "joint_limits.yaml"
        )
        command = (
            "set -e\n"
            "source /opt/ros/jazzy/setup.bash\n"
            f"source '{self.ws.install}/setup.bash'\n"
            "exec ros2 run iiwa_web iiwa_web_server --ros-args "
            f"-p host:=127.0.0.1 -p port:={self.port} "
            f"-p joint_limits_path:='{limits}' "
            "-p service_wait_timeout:=5.0"
        )
        self.log_handle = open(self.log_path, "w", encoding="utf-8")
        self.proc = subprocess.Popen(
            ["bash", "--noprofile", "--norc", "-c", command],
            cwd=self.ws.workdir,
            env=self.env,
            stdout=self.log_handle,
            stderr=subprocess.STDOUT,
            start_new_session=True,
            text=True,
        )
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.proc.poll() is not None:
                text = self.log_path.read_text(encoding="utf-8", errors="replace")
                raise AssertionError(
                    f"Веб-сервер завершился до готовности (код {self.proc.returncode}).\n{text[-4000:]}"
                )
            try:
                response = httpx.get(f"{self.base_url}/openapi.json", timeout=1.0)
                if response.status_code == 200:
                    return
            except Exception:
                pass
            time.sleep(0.15)
        text = self.log_path.read_text(encoding="utf-8", errors="replace")
        raise AssertionError(f"Веб-сервер не ответил на /openapi.json.\n{text[-4000:]}")

    def stop(self) -> None:
        if self.proc is not None:
            _terminate_process_group(self.proc, self.log_handle)
            self.proc = None
            self.log_handle = None


class VizServer:
    """Управляемый процесс iiwa_visualization_server (HTTP + мост Gzweb)."""

    def __init__(
        self,
        ws: InstalledWorkspace,
        env: dict[str, str],
        port: int,
        api_port: int,
        log_path: Path,
        *,
        gz_launch_root: Path,
        host: str = "127.0.0.1",
    ) -> None:
        self.ws = ws
        self.env = dict(env)
        self.port = int(port)
        self.api_port = int(api_port)
        self.host = host
        self.log_path = log_path
        self.gz_launch_root = gz_launch_root
        self.base_url = f"http://127.0.0.1:{self.port}"
        self.proc: Optional[subprocess.Popen] = None
        self.log_handle = None

    def start(self, timeout: float = 25.0) -> dict:
        config = _write_setting(
            self.ws, self.log_path.with_suffix(".yaml"), web_enabled=True, web_port=self.api_port
        )
        command = (
            "set -e\n"
            "source /opt/ros/jazzy/setup.bash\n"
            f"source '{self.ws.install}/setup.bash'\n"
            "exec ros2 run iiwa_visualization iiwa_visualization_server --ros-args "
            f"-p host:={self.host} -p port:={self.port} "
            f"-p config_path:='{config}' "
            f"-p gz_launch_root:='{self.gz_launch_root}' "
            "-p gz_launch_port:=0 -p use_sim_time:=false"
        )
        self.log_handle = open(self.log_path, "w", encoding="utf-8")
        self.proc = subprocess.Popen(
            ["bash", "--noprofile", "--norc", "-c", command],
            cwd=self.ws.workdir,
            env=self.env,
            stdout=self.log_handle,
            stderr=subprocess.STDOUT,
            start_new_session=True,
            text=True,
        )
        deadline = time.monotonic() + timeout
        last_error = ""
        while time.monotonic() < deadline:
            if self.proc.poll() is not None:
                text = self.log_path.read_text(encoding="utf-8", errors="replace")
                raise AssertionError(
                    f"Сервер iiwa_visualization завершился до готовности "
                    f"(код {self.proc.returncode}).\n{text[-4000:]}"
                )
            try:
                response = httpx.get(f"{self.base_url}/viewer/health", timeout=1.0)
                if response.status_code == 200:
                    data = response.json()
                    if data.get("ok") and data.get("gz_launch", {}).get("ready"):
                        return data
                    last_error = json.dumps(data, ensure_ascii=False)
            except Exception as exc:
                last_error = str(exc)
            time.sleep(0.2)
        text = self.log_path.read_text(encoding="utf-8", errors="replace")
        raise AssertionError(
            "Сервер iiwa_visualization не подтвердил готовность моста Gzweb.\n"
            f"Последняя ошибка: {last_error}\nЖурнал:\n{text[-5000:]}"
        )

    def stop(self) -> None:
        if self.proc is not None:
            _terminate_process_group(self.proc, self.log_handle)
            self.proc = None
            self.log_handle = None


class BrowserSession:
    """Headless Chrome через CDP: реальный DOM, ввод мыши и сетевые события."""

    def __init__(self, url: str, profile_dir: Path, log_path: Path) -> None:
        self.url = url
        self.profile_dir = profile_dir
        self.log_path = log_path
        self.port = _free_port()
        self.proc: Optional[subprocess.Popen] = None
        self.log_handle = None
        self.ws = None
        self._counter = 0
        self.events: list[dict[str, Any]] = []
        self.request_log: list[dict[str, Any]] = []
        self.responses: dict[int, dict[str, Any]] = {}

    def start(self, timeout: float = 20.0) -> None:
        self.profile_dir.mkdir(parents=True, exist_ok=True)
        env = {key: value for key, value in os.environ.items() if key != "DISPLAY"}
        env["HOME"] = str(self.profile_dir)
        env["LIBGL_ALWAYS_SOFTWARE"] = "1"
        self.env = dict(env)
        self.log_handle = open(self.log_path, "w", encoding="utf-8")
        command = [
            "/usr/bin/google-chrome",
            "--headless=new",
            "--no-sandbox",
            "--disable-dev-shm-usage",
            "--use-angle=swiftshader",
            "--enable-unsafe-swiftshader",
            "--ignore-gpu-blocklist",
            "--window-size=1440,960",
            f"--remote-debugging-port={self.port}",
            "--remote-allow-origins=*",
            f"--user-data-dir={self.profile_dir}",
            self.url,
        ]
        self.proc = subprocess.Popen(
            command,
            env=env,
            stdout=self.log_handle,
            stderr=subprocess.STDOUT,
            start_new_session=True,
            text=True,
        )
        deadline = time.monotonic() + timeout
        page = None
        while time.monotonic() < deadline:
            if self.proc.poll() is not None:
                text = self.log_path.read_text(encoding="utf-8", errors="replace")
                raise AssertionError(f"Chrome завершился до подключения CDP.\n{text[-3000:]}")
            try:
                response = httpx.get(
                    f"http://127.0.0.1:{self.port}/json/list", timeout=1.0
                )
                items = response.json()
                pages = [
                    item
                    for item in items
                    if item.get("type") == "page"
                    and str(item.get("url", "")).startswith("http://127.0.0.1")
                ]
                if pages:
                    page = pages[0]
                    break
            except Exception:
                pass
            time.sleep(0.2)
        assert page is not None, "Chrome не создал страницу для подключения по CDP"
        ws_url = str(page["webSocketDebuggerUrl"]).replace("localhost", "127.0.0.1")
        self.ws = ws_connect(ws_url, max_size=60 * 1024 * 1024)
        self._call("Page.enable")
        self._call("Runtime.enable")
        # Открываем целевую страницу повторно на случай стартовой about:blank.
        self._call("Page.navigate", {"url": self.url})

    def _call(self, method: str, params: Optional[dict[str, Any]] = None, timeout: float = 20.0) -> dict:
        assert self.ws is not None, "CDP ещё не подключён"
        self._counter += 1
        request_id = self._counter
        self.ws.send(json.dumps({"id": request_id, "method": method, "params": params or {}}))
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            remaining = max(0.05, deadline - time.monotonic())
            try:
                raw = self.ws.recv(timeout=remaining)
            except TimeoutError as exc:
                raise AssertionError(f"CDP {method} не ответил за {timeout} с") from exc
            message = json.loads(raw)
            if message.get("id") == request_id:
                if "error" in message:
                    raise AssertionError(f"Ошибка CDP {method}: {message['error']}")
                return message.get("result", {})
            if "method" in message:
                self._handle_event(message)
        raise AssertionError(f"CDP {method} не получил ответ за {timeout} с")

    def _handle_event(self, message: dict[str, Any]) -> None:
        # Кадры камер и сетевые события браузера не накапливаем: для контракта
        # достаточно состояния приложения, а очередь CDP должна оставаться лёгкой.
        method = str(message.get("method", ""))
        if method in ("Page.frameNavigated", "Runtime.exceptionThrown"):
            self.events.append({"method": method})
            if len(self.events) > 200:
                self.events.pop(0)

    def eval(self, expression: str, timeout: float = 20.0) -> Any:
        result = self._call(
            "Runtime.evaluate",
            {
                "expression": expression,
                "returnByValue": True,
                "awaitPromise": True,
                "userGesture": True,
            },
            timeout=timeout,
        )
        if result.get("exceptionDetails"):
            details = result["exceptionDetails"]
            text = details.get("text", "")
            exception = details.get("exception", {})
            description = exception.get("description") or text
            raise AssertionError(f"Ошибка JavaScript в браузере: {description}")
        return result.get("result", {}).get("value")

    def state(self) -> dict[str, Any]:
        return self.eval(
            "(() => { if (!window.__viewer || !window.__viewer.getState) return null;"
            " return window.__viewer.getState(); })()"
        )

    def wait_until(
        self,
        predicate: Callable[[Any], bool],
        *,
        expression: Optional[str] = None,
        timeout: float = 30.0,
        interval: float = 0.25,
        message: str = "условие браузера",
    ) -> Any:
        deadline = time.monotonic() + timeout
        last = None
        while time.monotonic() < deadline:
            value = self.eval(expression) if expression is not None else self.state()
            last = value
            try:
                if predicate(value):
                    return value
            except Exception:
                pass
            time.sleep(interval)
        raise AssertionError(
            f"Не дождались: {message} за {timeout} с; последнее значение: "
            f"{json.dumps(last, ensure_ascii=False, default=str)[:3000]}"
        )

    def mouse(self, event_type: str, x: float, y: float, button: str = "left", buttons: int = 0, delta_y: float = 0.0) -> None:
        params: dict[str, Any] = {
            "type": event_type,
            "x": float(x),
            "y": float(y),
            "button": button if event_type != "mouseMoved" or buttons else "none",
            "buttons": int(buttons),
            "clickCount": 1 if event_type in ("mousePressed", "mouseReleased") else 0,
        }
        if event_type == "mouseWheel":
            params["deltaX"] = 0.0
            params["deltaY"] = float(delta_y)
            params["button"] = "none"
        self._call("Input.dispatchMouseEvent", params)

    def click_point(self, x: float, y: float) -> None:
        self.mouse("mouseMoved", x, y)
        self.mouse("mousePressed", x, y, button="left", buttons=1)
        self.mouse("mouseReleased", x, y, button="left", buttons=0)

    def element_center(self, selector: str) -> tuple[float, float]:
        self.eval(
            "((sel) => { const el = document.querySelector(sel);"
            " if (!el) throw new Error('Нет элемента ' + sel);"
            " el.scrollIntoView({block:'center', inline:'center'}); return true; })"
            f"({json.dumps(selector)})"
        )
        rect = self.eval(
            "((sel) => { const el = document.querySelector(sel);"
            " const r = el.getBoundingClientRect();"
            " return {x: r.left + r.width/2, y: r.top + r.height/2,"
            " w: r.width, h: r.height}; })"
            f"({json.dumps(selector)})"
        )
        assert rect and rect["w"] > 0 and rect["h"] > 0, f"Элемент {selector} не виден: {rect}"
        return float(rect["x"]), float(rect["y"])

    def click(self, selector: str) -> None:
        last = None
        for _attempt in range(3):
            info = self.eval(
                "((sel) => { const el = document.querySelector(sel);"
                " if (!el) throw new Error('Нет элемента ' + sel);"
                " el.scrollIntoView({block:'center', inline:'center'});"
                " const r = el.getBoundingClientRect();"
                " const x = r.left + r.width / 2, y = r.top + r.height / 2;"
                " const hit = document.elementFromPoint(x, y);"
                " return {x, y, w: r.width, h: r.height,"
                "   ok: Boolean(hit && (hit === el || el.contains(hit))),"
                "   hit: hit ? (hit.id || hit.tagName) : 'none'}; })"
                f"({json.dumps(selector)})"
            )
            last = info
            assert info and info["w"] > 0 and info["h"] > 0, (
                f"Элемент {selector} не виден: {info}"
            )
            if info.get("ok"):
                x, y = float(info["x"]), float(info["y"])
                self.mouse("mouseMoved", x, y)
                time.sleep(0.03)
                self.mouse("mousePressed", x, y, button="left", buttons=1)
                time.sleep(0.03)
                self.mouse("mouseReleased", x, y, button="left", buttons=0)
                time.sleep(0.05)
                return
            time.sleep(0.1)
        raise AssertionError(f"Элемент {selector} перекрыт при клике: {last}")

    def drag(self, x1: float, y1: float, x2: float, y2: float, *, steps: int = 8) -> None:
        self.mouse("mouseMoved", x1, y1)
        self.mouse("mousePressed", x1, y1, button="left", buttons=1)
        for index in range(1, steps + 1):
            t = index / steps
            x = x1 + (x2 - x1) * t
            y = y1 + (y2 - y1) * t
            self.mouse("mouseMoved", x, y, button="left", buttons=1)
            time.sleep(0.03)
        self.mouse("mouseReleased", x2, y2, button="left", buttons=0)

    def set_input(self, selector: str, value: str) -> None:
        self.eval(
            "((sel, value) => { const el = document.querySelector(sel);"
            " if (!el) throw new Error('Нет элемента ' + sel);"
            " el.focus(); el.value = value;"
            " el.dispatchEvent(new Event('input', {bubbles:true}));"
            " el.dispatchEvent(new Event('change', {bubbles:true})); return true; })"
            f"({json.dumps(selector)}, {json.dumps(value)})"
        )

    def close(self) -> None:
        if self.ws is not None:
            try:
                self.ws.close()
            except Exception:
                pass
            self.ws = None
        if self.proc is not None:
            _terminate_process_group(self.proc, self.log_handle)
            self.proc = None
            self.log_handle = None


@dataclass
class ViewerStack:
    """Изолированный стек: симуляция, /api/v1, Gzweb-мост и браузер."""

    ws: InstalledWorkspace
    tmp: Path
    env: dict[str, str]
    domain: str
    drive_domain: str
    partition: str
    setting: Path
    launch: Optional[LaunchSession] = None
    api: Optional[ApiServer] = None
    viz: Optional[VizServer] = None
    browser: Optional[BrowserSession] = None
    api_port: int = 0
    viz_port: int = 0
    gz_launch: Optional[GzLaunchPackage] = None

    @property
    def api_base(self) -> str:
        return f"http://127.0.0.1:{self.api_port}"

    @property
    def viz_base(self) -> str:
        return f"http://127.0.0.1:{self.viz_port}"

    def client(self) -> httpx.Client:
        return httpx.Client(base_url=self.api_base, timeout=40.0)

    def start_viz(self) -> dict:
        assert self.viz is not None
        return self.viz.start()

    def stop(self) -> None:
        if self.browser is not None:
            self.browser.close()
            self.browser = None
        if self.viz is not None:
            self.viz.stop()
        if self.api is not None:
            self.api.stop()
        if self.launch is not None:
            self.launch.stop()
        if self.partition:
            remaining = _wait_no_marker_pids(self.partition)
            assert not remaining, f"После остановки остались процессы сессии: {remaining}"


def _base_env(ws: InstalledWorkspace, tmp: Path, gz_launch: GzLaunchPackage) -> tuple[dict[str, str], str, str, str]:
    """Уникальные ROS_DOMAIN_ID, домен привода и GZ_PARTITION без DISPLAY."""
    env = _clean_env(tmp / "home")
    (tmp / "home").mkdir(parents=True, exist_ok=True)
    suffix = uuid.uuid4().hex[:10]
    public_domain = 180 + (uuid.uuid4().int % 40)
    drive_domain = 30 + (uuid.uuid4().int % 50)
    if drive_domain == public_domain:
        drive_domain = (drive_domain + 1) % 232
    partition = f"iiwa7_stage13_{suffix}"
    env.update(
        {
            "ROS_DOMAIN_ID": str(public_domain),
            "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
            "GZ_PARTITION": partition,
            "IIWA_GZ_LAUNCH_ROOT": str(gz_launch.root),
        }
    )
    return env, str(public_domain), str(drive_domain), partition


def _start_stack(
    ws: InstalledWorkspace,
    gz_launch: GzLaunchPackage,
    tmp: Path,
    *,
    setting: Path,
    launch_extra: str,
    manage_api_and_viz: bool,
) -> ViewerStack:
    """Запускает launch и, при необходимости, отдельные API и мост Gzweb."""
    env, domain, drive_domain, partition = _base_env(ws, tmp, gz_launch)
    stack = ViewerStack(
        ws=ws,
        tmp=tmp,
        env=env,
        domain=domain,
        drive_domain=drive_domain,
        partition=partition,
        setting=setting,
        gz_launch=gz_launch,
    )
    stack.launch = LaunchSession(
        ws,
        setting,
        env,
        tmp / "launch.log",
        extra_args=(
            f"motion_manager:=true motion_drive_domain:={drive_domain} {launch_extra}"
        ),
    )
    stack.launch.wait_ready(timeout=85.0)
    if manage_api_and_viz:
        stack.api_port = _free_port()
        stack.viz_port = _free_port()
        stack.api = ApiServer(ws, env, stack.api_port, tmp / "api.log")
        stack.api.start()
        stack.viz = VizServer(
            ws,
            env,
            stack.viz_port,
            stack.api_port,
            tmp / "viz.log",
            gz_launch_root=gz_launch.root,
        )
        stack.start_viz()
    return stack


def _start_browser(stack: ViewerStack, url: str) -> BrowserSession:
    browser = BrowserSession(
        url,
        stack.tmp / "chrome_profile",
        stack.tmp / "chrome.log",
    )
    browser.start()
    browser.wait_until(
        lambda state: isinstance(state, dict) and state.get("page_token"),
        timeout=20.0,
        message="инициализация клиента iiwa_visualization",
    )
    stack.browser = browser
    return browser


@pytest.fixture(scope="module")
def viewer_stack(
    installed_workspace: InstalledWorkspace,
    gz_launch_package: GzLaunchPackage,
    tmp_path_factory: pytest.TempPathFactory,
) -> ViewerStack:
    """Основной стек: workspace.sdf, обе камеры, Motion Manager и браузер."""
    tmp = tmp_path_factory.mktemp("browser_viewer_stack")
    setting = _write_setting(
        installed_workspace,
        tmp / "setting.yaml",
        cameras=_default_camera_entries(),
        web_enabled=False,
    )
    stack = _start_stack(
        installed_workspace,
        gz_launch_package,
        tmp,
        setting=setting,
        launch_extra="",
        manage_api_and_viz=True,
    )
    _start_browser(stack, f"{stack.viz_base}/")
    try:
        yield stack
    finally:
        stack.stop()


def _api_request(client: httpx.Client, method: str, path: str, body: Any = None, timeout: float = 40.0):
    kwargs: dict[str, Any] = {"timeout": timeout}
    if body is not None:
        kwargs["json"] = body
    return httpx.request(method, f"{client.base_url}{path}", **kwargs)


def _wait_api(
    condition: Callable[[], Any],
    timeout: float = 40.0,
    interval: float = 0.2,
    message: str = "условие API",
) -> Any:
    deadline = time.monotonic() + timeout
    last = None
    while time.monotonic() < deadline:
        try:
            value = condition()
            last = value
            if value:
                return value
        except Exception as exc:
            last = str(exc)
        time.sleep(interval)
    raise AssertionError(f"Не дождались: {message} за {timeout} с; последнее: {last}")


def _sim_status(client: httpx.Client) -> dict:
    response = _api_request(client, "GET", "/api/v1/simulation/status", timeout=10.0)
    assert response.status_code == 200, response.text
    return response.json()


def _scene_objects(client: httpx.Client) -> dict:
    response = _api_request(client, "GET", "/api/v1/scene/objects", timeout=15.0)
    assert response.status_code == 200, response.text
    return response.json()


def _object_by_id(client: httpx.Client, object_id: str) -> Optional[dict]:
    data = _scene_objects(client)
    for item in data.get("objects", []):
        if item.get("id") == object_id:
            return item
    return None


def _create_object(client: httpx.Client, object_id: str, pose: dict, *, is_static: bool = False) -> dict:
    body = {
        "id": object_id,
        "shape": "box",
        "dimensions": {"x": 0.12, "y": 0.12, "z": 0.12},
        "pose": pose,
        "is_static": bool(is_static),
        "replace": True,
    }
    response = _api_request(client, "POST", "/api/v1/scene/objects", body, timeout=30.0)
    assert response.status_code == 200, response.text
    data = response.json()
    assert data.get("success") is True, data
    return data


def _pose_position(obj: dict) -> list[float]:
    position = obj.get("pose", {}).get("position", {})
    return [float(position.get("x", 0.0)), float(position.get("y", 0.0)), float(position.get("z", 0.0))]


def _pose_distance(a: dict, b: dict) -> float:
    pa = _pose_position(a)
    pb = _pose_position(b)
    return math.sqrt(sum((pa[i] - pb[i]) ** 2 for i in range(3)))


def _wait_task(
    client: httpx.Client,
    task_id: str,
    timeout: float = 60.0,
) -> dict:
    def check():
        response = _api_request(client, "GET", f"/api/v1/tasks/{task_id}", timeout=10.0)
        if response.status_code != 200:
            return None
        data = response.json()
        if data.get("state") in ("succeeded", "failed", "canceled"):
            return data
        return None

    return _wait_api(check, timeout=timeout, message=f"завершение задачи {task_id}")


def _move_joints_plan_and_execute(client: httpx.Client, joints: list[float], timeout: float = 60.0) -> dict:
    body = {
        "pipeline": "pilz",
        "planner": "PTP",
        "velocity_scale": 0.35,
        "acceleration_scale": 0.2,
        "mode": "plan_and_execute",
        "joints": [float(value) for value in joints],
    }
    response = _api_request(client, "POST", "/api/v1/motion/joints", body, timeout=20.0)
    assert response.status_code == 202, response.text
    accepted = response.json()
    task = _wait_task(client, str(accepted["task_id"]), timeout=timeout)
    assert task["state"] == "succeeded", f"Движение не выполнено: {task}"
    return task


def _current_joints(client: httpx.Client) -> list[float]:
    response = _api_request(client, "GET", "/api/v1/robot/joints", timeout=10.0)
    assert response.status_code == 200, response.text
    return [float(v) for v in response.json()["positions"]]


def _tf_link_pose(client: httpx.Client, link_name: str) -> dict:
    joints = _current_joints(client)
    body = {"from_frame": "base_link", "to_frame": link_name, "joints": joints}
    response = _api_request(client, "POST", "/api/v1/kinematics/transform", body, timeout=15.0)
    assert response.status_code == 200, response.text
    data = response.json()
    assert data.get("success") is True, data
    return data


def _assert_access_state(client: httpx.Client, *, expected_reachable: bool = True) -> None:
    status = _sim_status(client)
    assert status.get("success") is True
    assert status.get("inconsistent") is not True
    data = status.get("status", status)
    if expected_reachable:
        assert data.get("consistent") is True, data
    assert data.get("bridge_state") in ("connected", "not_applicable", "recovering"), data


def _assert_pose_close(
    actual_pos: list[float],
    actual_quat: list[float],
    tf_data: dict,
    *,
    pos_tol: float = 0.02,
    ang_tol: float = 0.05,
) -> None:
    transform = tf_data["transform"]
    pos = transform["position"]
    ori = transform["orientation"]["quaternion"]
    expected_pos = [float(pos["x"]), float(pos["y"]), float(pos["z"])]
    expected_quat = [float(ori["x"]), float(ori["y"]), float(ori["z"]), float(ori["w"])]
    distance = math.sqrt(sum((actual_pos[i] - expected_pos[i]) ** 2 for i in range(3)))
    dot = abs(sum(actual_quat[i] * expected_quat[i] for i in range(4)))
    dot = max(-1.0, min(1.0, dot))
    angle = 2.0 * math.acos(dot)
    assert distance <= pos_tol, (
        f"Поза в браузере расходится с TF: {actual_pos} против {expected_pos} "
        f"(разница {distance:.4f} м)"
    )
    assert angle <= ang_tol, (
        f"Ориентация в браузере расходится с TF: угол {angle:.4f} рад"
    )



def _quaternion_angle(first: list[float], second: list[float]) -> float:
    """Угол между двумя кватернионами [x, y, z, w] в радианах."""
    dot = abs(sum(float(first[i]) * float(second[i]) for i in range(4)))
    dot = max(-1.0, min(1.0, dot))
    return 2.0 * math.acos(dot)

def _browser_messages_include_cyrillic(browser: BrowserSession) -> None:
    text = str(browser.eval("document.body.innerText"))
    assert CYRILLIC.search(text), f"Интерфейс должен быть на русском: {text[:500]}"


# ---------------------------------------------------------------------------
# Минимальная сцена с patron и сверка поз по TF на двух положениях
# ---------------------------------------------------------------------------


def test_minimal_scene_patron_tf_two_positions_and_launch_integration(
    installed_workspace: InstalledWorkspace,
    gz_launch_package: GzLaunchPackage,
    tmp_path_factory: pytest.TempPathFactory,
) -> None:
    """Минимальная сцена empty.sdf: робот и patron, TF в двух положениях."""
    tmp = tmp_path_factory.mktemp("browser_viewer_minimal")
    api_port = _free_port()
    viz_port = _free_port()
    setting = _write_setting(
        installed_workspace,
        tmp / "setting.yaml",
        world="pkg://iiwa_description/gazebo/worlds/empty.sdf",
        cameras=[],
        web_enabled=True,
        web_port=api_port,
        web_host="127.0.0.1",
    )
    env, _domain, drive_domain, partition = _base_env(
        installed_workspace, tmp, gz_launch_package
    )
    # Настоящий запуск bringup с viewer=web: узел iiwa_visualization должен
    # подняться штатно вместе с API и симуляцией.
    launch = LaunchSession(
        installed_workspace,
        setting,
        env,
        tmp / "launch.log",
        extra_args=(
            f"motion_manager:=true motion_drive_domain:={drive_domain} "
            "visualization:=true "
            f"visualization_host:=127.0.0.1 visualization_port:={viz_port}"
        ),
        runtime_viewer="web",
    )
    browser = None
    try:
        launch.wait_ready(timeout=85.0)
        _wait_api(
            lambda: httpx.get(f"http://127.0.0.1:{api_port}/openapi.json", timeout=1.0).status_code == 200,
            timeout=30.0,
            message="API /api/v1 в профиле viewer=web",
        )
        health = _wait_api(
            lambda: (
                lambda r: r.json()
                if r.status_code == 200 and r.json().get("ok")
                else None
            )(httpx.get(f"http://127.0.0.1:{viz_port}/viewer/health", timeout=1.0)),
            timeout=30.0,
            message="готовность узла iiwa_visualization из launch",
        )
        assert health["gz_launch"]["ready"] is True, health
        assert health["api"] == {"host": "127.0.0.1", "port": api_port}
        browser = BrowserSession(
            f"http://127.0.0.1:{viz_port}/",
            tmp / "chrome_profile",
            tmp / "chrome.log",
        )
        browser.start()
        browser.wait_until(
            lambda state: isinstance(state, dict)
            and state.get("connection") == "connected"
            and state.get("models", {}).get("robot_loaded")
            and state.get("models", {}).get("patron_loaded"),
            timeout=35.0,
            message="загрузка минимальной сцены с patron",
        )
        state = browser.state()
        models = state["models"]
        assert models.get("table_loaded") is False, "В empty.sdf не должно быть стола"
        assert models.get("patron_mesh_found") is True, models
        _browser_messages_include_cyrillic(browser)

        client = httpx.Client(base_url=f"http://127.0.0.1:{api_port}", timeout=40.0)
        token = state["page_token"]
        q0 = _current_joints(client)
        tf0 = _tf_link_pose(client, "link7")
        pose0 = _wait_browser_robot_link7(browser, tf0)
        assert pose0.get("position") and pose0.get("quaternion")

        q1 = list(q0)
        q1[1] = float(q0[1]) + 0.12
        _move_joints_plan_and_execute(client, q1, timeout=60.0)
        tf1 = _tf_link_pose(client, "link7")
        pose1 = _wait_browser_robot_link7(browser, tf1)
        delta = math.sqrt(
            sum((pose1["position"][i] - pose0["position"][i]) ** 2 for i in range(3))
        )
        angle = _quaternion_angle(pose0["quaternion"], pose1["quaternion"])
        assert delta > 0.01 or angle > 0.05, (
            f"Поза робота в браузере не изменилась: {pose0} -> {pose1}"
        )
        assert browser.state()["page_token"] == token, "Обновление позы перезагрузило страницу"
        _browser_messages_include_cyrillic(browser)
    finally:
        if browser is not None:
            browser.close()
        launch.stop()
        remaining = _wait_no_marker_pids(partition)
        assert not remaining, f"После минимальной сцены остались процессы: {remaining}"


def _wait_browser_robot_link7(browser: BrowserSession, tf_data: dict) -> dict:
    """Дожидается совпадения локальной позы link7 в Gzweb с TF base_link→link7."""

    def matched(state):
        if not isinstance(state, dict):
            return False
        pose = state.get("robot_pose", {}).get("link7_local")
        if not pose:
            return False
        try:
            _assert_pose_close(
                pose["position"], pose["quaternion"], tf_data, pos_tol=0.025, ang_tol=0.06
            )
            return True
        except AssertionError:
            return False

    state = browser.wait_until(
        matched,
        timeout=20.0,
        message="совпадение позы link7 в браузере с TF",
    )
    return state["robot_pose"]["link7_local"]


# ---------------------------------------------------------------------------
# Установка, конфигурация и чистота ресурсов
# ---------------------------------------------------------------------------


def test_visualization_installed_assets_config_and_bridge_contract(
    installed_workspace: InstalledWorkspace,
    gz_launch_package: GzLaunchPackage,
) -> None:
    """Пакет, конфигурация и локальные ресурсы Gzweb установлены в share."""
    ws = installed_workspace
    env = _clean_env(ws.home)
    code = r"""
import json
import pathlib
import yaml
from ament_index_python.packages import get_package_share_directory

vshare = pathlib.Path(get_package_share_directory("iiwa_visualization"))
cshare = pathlib.Path(get_package_share_directory("iiwa_config"))
web = vshare / "web"
assets = {
    "index": (web / "index.html").is_file(),
    "app": (web / "app.js").is_file(),
    "style": (web / "style.css").is_file(),
    "vendor": (web / "vendor" / "gzweb.bundle.js").is_file(),
    "vendor_size": (web / "vendor" / "gzweb.bundle.js").stat().st_size
    if (web / "vendor" / "gzweb.bundle.js").is_file()
    else 0,
    "version": (web / "vendor" / "VERSION.txt").is_file(),
}
config_path = cshare / "config" / "setting.yaml"
config = yaml.safe_load(config_path.read_text(encoding="utf-8"))
import tempfile
from iiwa_visualization.config import VisualizationConfigError, load_visualization_config

with tempfile.TemporaryDirectory() as tmp:
    candidate = pathlib.Path(tmp) / "cobot-setting.yaml"
    for port in (None, False, 0, -1, 65536, 1.5, "порт"):
        invalid = {**config, "web": {**config["web"], "port": port}}
        candidate.write_text(yaml.safe_dump(invalid, allow_unicode=True), encoding="utf-8")
        try:
            load_visualization_config(str(candidate))
        except VisualizationConfigError as exc:
            assert "web.port" in str(exc) and any("а" <= c <= "я" for c in str(exc))
        else:
            raise AssertionError(f"Допущен неверный web.port: {port!r}")
print(json.dumps({
    "share": str(vshare),
    "config_path": str(config_path),
    "assets": assets,
    "config": config,
}, ensure_ascii=False))
"""
    result = _bash(ws, env, "python3 - <<'PY'\n" + code + "\nPY", timeout=90)
    assert result.returncode == 0, result.stderr
    data = json.loads([line for line in result.stdout.splitlines() if line.strip()][-1])
    assert data["assets"]["index"] and data["assets"]["app"] and data["assets"]["style"], data
    assert data["assets"]["vendor"] and data["assets"]["vendor_size"] > 100_000, data
    assert data["assets"]["version"], data
    version_text = (
        ws.install
        / "iiwa_visualization"
        / "share"
        / "iiwa_visualization"
        / "web"
        / "vendor"
        / "VERSION.txt"
    ).read_text(encoding="utf-8")
    assert "gzweb 3.0.2" in version_text, version_text
    assert "gz-launch" in version_text
    config = data["config"]["visualization"]
    assert "api" not in config
    assert config["ui"]["motion_commands"] is False, config
    assert config["gzweb"]["read_only"] is True, config
    assert isinstance(config["gzweb"]["allowed_topics"], list), config
    assert any("dynamic_pose" in item for item in config["gzweb"]["allowed_topics"])
    assert any("iiwa_description" in item for item in config["gzweb"]["asset_roots"])
    # Установленный share не ссылается на исходное дерево.
    share_path = Path(data["share"]).resolve()
    assert share_path.is_relative_to((ws.install).resolve()), share_path
    assert not share_path.is_relative_to(SRC.resolve()), share_path
    assert not (share_path / "web" / "vendor" / "node_modules").exists()
    # В установленном пакете нет Python-кэша и временных файлов.
    assert not list(share_path.rglob("__pycache__")), "В share попал __pycache__"
# ---------------------------------------------------------------------------
# Обзор: живой мир, камеры вращения/панорамирования/масштаба и позы
# ---------------------------------------------------------------------------


def test_overview_live_world_controls_and_pose_without_reload(viewer_stack: ViewerStack) -> None:
    """«Обзор»: мир без дисплея, стол/робот/patron, орбита и поза без reload."""
    browser = viewer_stack.browser
    assert browser is not None
    assert "DISPLAY" not in browser.env, "Браузер запускается без DISPLAY сервера"
    assert "DISPLAY" not in viewer_stack.env, "Стенд работает без DISPLAY сервера"
    state = browser.wait_until(
        lambda st: isinstance(st, dict)
        and st.get("connection") == "connected"
        and st.get("models", {}).get("table_loaded")
        and st.get("models", {}).get("robot_loaded")
        and st.get("models", {}).get("patron_loaded"),
        timeout=40.0,
        message="загрузка стола, робота и инструмента patron",
    )
    models = state["models"]
    assert models["table_loaded"] is True, models
    assert models["robot_loaded"] is True, models
    assert models["patron_mesh_found"] is True, models
    assert models.get("table_mesh_count", 0) >= 4, (
        f"Стол загружен не полностью (OBJ-меши): {models}"
    )
    assert models.get("robot_mesh_count", 0) >= 10, models
    assert int(state.get("render_triangles", 0)) > 0, (
        f"WebGL не отрисовал геометрию: {state.get('render_triangles')}"
    )
    _browser_messages_include_cyrillic(browser)
    for required_text in ("Стол", "Робот", "Инструмент patron", "Связь установлена"):
        assert required_text in str(browser.eval("document.body.innerText")), required_text

    # Реальный ввод мышью: вращение, панорамирование, масштабирование.
    canvas = browser.eval(
        "(() => { const c = document.querySelector('#gz-scene canvas');"
        " const r = c.getBoundingClientRect(); return {x:r.left, y:r.top, w:r.width, h:r.height}; })()"
    )
    assert canvas and canvas["w"] > 200 and canvas["h"] > 200, canvas
    cx = canvas["x"] + canvas["w"] * 0.5
    cy = canvas["y"] + canvas["h"] * 0.35
    cam0 = browser.eval("window.__viewer.getCameraState()")
    browser.drag(cx, cy, cx + 90, cy + 30)
    time.sleep(0.4)
    cam_rotate = browser.eval("window.__viewer.getCameraState()")
    assert cam_rotate["position"] != cam0["position"], "Вращение не изменило камеру"
    browser.mouse("mouseMoved", cx, cy)
    browser.mouse("mousePressed", cx, cy, button="right", buttons=2)
    browser.mouse("mouseMoved", cx + 70, cy + 20, button="right", buttons=2)
    browser.mouse("mouseReleased", cx + 70, cy + 20, button="right", buttons=0)
    time.sleep(0.4)
    cam_pan = browser.eval("window.__viewer.getCameraState()")
    assert cam_pan["target"] != cam_rotate["target"], "Панорамирование не изменило цель камеры"
    browser.mouse("mouseWheel", cx, cy, delta_y=-420.0)
    time.sleep(0.4)
    cam_zoom = browser.eval("window.__viewer.getCameraState()")
    dist_pan = math.dist(cam_pan["position"], cam_pan["target"])
    dist_zoom = math.dist(cam_zoom["position"], cam_zoom["target"])
    assert abs(dist_zoom - dist_pan) > 0.02, (
        f"Масштабирование не изменило дистанцию камеры: {dist_pan} -> {dist_zoom}"
    )

    # Два положения робота: поза link7 в Gzweb сверяется с TF без перезагрузки.
    client = viewer_stack.client()
    state = browser.state()
    token = state["page_token"]
    q0 = _current_joints(client)
    tf0 = _tf_link_pose(client, "link7")
    pose0 = _wait_browser_robot_link7(browser, tf0)
    q1 = list(q0)
    q1[1] = float(q0[1]) + 0.15
    _move_joints_plan_and_execute(client, q1, timeout=70.0)
    tf1 = _tf_link_pose(client, "link7")
    pose1 = _wait_browser_robot_link7(browser, tf1)
    moved = math.dist(pose0["position"], pose1["position"])
    turned = _quaternion_angle(pose0["quaternion"], pose1["quaternion"])
    assert moved > 0.015 or turned > 0.05, (
        f"Поза робота не обновилась без перезагрузки: {moved} м, {turned} рад"
    )
    current = browser.state()
    assert current["page_token"] == token, "Страница перезагрузилась при движении робота"
    assert current["page_reloads"] <= 1, current.get("page_reloads")

    # Конфигурация моста: только чтение сцены, управление — через /api/v1.
    config = httpx.get(f"{viewer_stack.viz_base}/viewer/config.json", timeout=5.0).json()
    assert config["api"] == {"host": "127.0.0.1", "port": viewer_stack.api_port}
    assert config.get("motion_commands") is False, config
    assert config.get("read_only") is True, config
    assert config.get("gzweb_library", {}).get("name") == "gzweb", config
    assert config.get("gzweb_library", {}).get("version") == "3.0.2", config


def _read_gazebo_pose(stack: ViewerStack, world: str, entity_name: str) -> Optional[dict]:
    """Читает позу сущности из Gazebo Transport (реальный симулятор)."""
    env = dict(stack.env)
    result = subprocess.run(
        [
            "gz",
            "topic",
            "-e",
            "-t",
            f"/world/{world}/pose/info",
            "--json-output",
            "-n",
            "1",
        ],
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=10,
        # gz-инструмент наследует PATH из окружения теста; ROS-окружение нужно
        # для поиска установленного gz_tools_vendor.
        env={**env, "PATH": os.environ.get("PATH", "")},
        shell=False,
    )
    if result.returncode != 0:
        # Запускаем через bash с source ROS, если gz не найден напрямую.
        command = (
            "source /opt/ros/jazzy/setup.bash\n"
            f"gz topic -e -t /world/{world}/pose/info --json-output -n 1"
        )
        result = subprocess.run(
            ["bash", "--noprofile", "--norc", "-c", command],
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            timeout=10,
            env=env,
        )
    if result.returncode != 0:
        raise AssertionError(f"Не удалось прочитать pose/info Gazebo: {result.stderr}")
    for line in result.stdout.splitlines():
        line = line.strip()
        if not line.startswith("{"):
            continue
        data = json.loads(line)
        for item in data.get("pose", []):
            if item.get("name") == entity_name:
                return item
    return None


# ---------------------------------------------------------------------------
# Наблюдение: камеры, время, предпросмотр плана и потеря связи
# ---------------------------------------------------------------------------


def test_observation_cameras_time_plan_preview_and_reconnect(
    viewer_stack: ViewerStack,
) -> None:
    """«Наблюдение»: оба RGB-D потока, план до исполнения и потеря связи."""
    browser = viewer_stack.browser
    client = viewer_stack.client()
    assert browser is not None
    browser.wait_until(
        lambda st: isinstance(st, dict)
        and st.get("connection") == "connected"
        and st.get("cameras", {}).get("d455_top", {}).get("rgb", {}).get("loaded")
        and st.get("cameras", {}).get("d455_hand", {}).get("rgb", {}).get("loaded")
        and st.get("cameras", {}).get("d455_top", {}).get("depth", {}).get("loaded")
        and st.get("cameras", {}).get("d455_top", {}).get("points", {}).get("loaded")
        and st.get("cameras", {}).get("d455_hand", {}).get("depth", {}).get("loaded")
        and st.get("cameras", {}).get("d455_hand", {}).get("points", {}).get("loaded")
        and st.get("cameras", {}).get("d455_top", {}).get("info", {}).get("loaded")
        and st.get("cameras", {}).get("d455_hand", {}).get("info", {}).get("loaded")
        and st.get("cameras", {}).get("d455_top", {}).get("pose", {}).get("loaded")
        and st.get("cameras", {}).get("d455_hand", {}).get("pose", {}).get("loaded"),
        timeout=45.0,
        message="кадры RGB, глубины, облаков, CameraInfo и поз обеих камер",
    )
    state = browser.state()
    for camera_id in ("d455_top", "d455_hand"):
        camera = state["cameras"][camera_id]
        assert camera["available"] is True, camera
        assert camera["rgb"]["loaded"] is True, camera
        assert camera["rgb"]["width"] > 0 and camera["rgb"]["height"] > 0, camera
        assert camera["rgb"]["data_url_length"] > 100, camera
        assert camera["depth"]["loaded"] is True, camera
        assert camera["depth"]["finite"] > 0, camera
        assert camera["depth"]["min"] >= 0.0, camera
        assert camera["points"]["loaded"] is True, camera
        assert camera["points"]["finite"] > 0, camera
        assert camera["info"]["loaded"] is True, camera
        assert len(camera["info"]["k"]) >= 9, camera
        assert camera["pose"]["loaded"] is True, camera
        pose_pos = camera["pose"]["position"]
        assert len(pose_pos) == 3 and all(math.isfinite(float(v)) for v in pose_pos), camera
        # Элементы интерфейса действительно обновлены.
        dom = browser.eval(
            "(() => { const el = document.querySelector("
            f"'[data-camera=\"{camera_id}\"]'); return el ? el.innerText : ''; }})()"
        )
        for marker in ("RGB", "Глубина", "Облака", "CameraInfo", "Поза"):
            assert marker in str(dom), f"В панели {camera_id} нет раздела {marker}: {dom[:400]}"
    # Панель времени на русском и содержит симуляционное время.
    time_text = str(browser.eval("document.querySelector('#time-panel').innerText"))
    assert "Время симуляции" in time_text, time_text
    assert "Скорость" in time_text and "Пауза" in time_text, time_text

    # Предпросмотр плана до исполнения: план создаётся вне интерфейса (тестом),
    # а интерфейс только читает сохранённую траекторию и показывает её.
    q_before = _current_joints(client)
    target = list(q_before)
    target[0] = float(q_before[0]) + 0.09
    plan_body = {
        "pipeline": "pilz",
        "planner": "PTP",
        "velocity_scale": 0.3,
        "acceleration_scale": 0.2,
        "mode": "plan_only",
        "joints": target,
    }
    plan_resp = _api_request(client, "POST", "/api/v1/motion/joints", plan_body, timeout=20.0)
    assert plan_resp.status_code == 202, plan_resp.text
    plan_task = _wait_task(client, str(plan_resp.json()["task_id"]), timeout=60.0)
    assert plan_task["state"] == "succeeded", plan_task
    plan_result = _api_request(
        client, "GET", f"/api/v1/tasks/{plan_task['task_id']}/result", timeout=15.0
    )
    assert plan_result.status_code == 200, plan_result.text
    trajectory_id = plan_result.json()["trajectory_id"]
    assert trajectory_id, plan_result.json()
    # Интерфейс сам обновляет список траекторий или получает его по кнопке.
    browser.eval("window.__viewer.refreshTrajectories()")
    preview_state = browser.wait_until(
        lambda st: (
            bool(st.get("preview"))
            if isinstance(st, dict)
            and st.get("preview")
            and st["preview"].get("trajectory_id") == trajectory_id
            and st["preview"].get("visible") is True
            and int(st["preview"].get("point_count", 0)) >= 2
            else False
        ),
        timeout=30.0,
        message="предпросмотр сохранённой траектории до исполнения",
    )
    preview = preview_state["preview"]
    assert preview["in_scene"] is True, preview
    assert preview["motion_executed"] is False, preview
    preview_text = str(browser.eval("document.querySelector('#trajectory-panel').innerText"))
    assert "Предпросмотр" in preview_text, preview_text
    assert trajectory_id in preview_text, preview_text
    # Робот не двигался: предпросмотр не отправлял команды исполнения.
    time.sleep(1.0)
    q_after = _current_joints(client)
    assert max(abs(a - b) for a, b in zip(q_before, q_after)) < 0.005, (
        f"Предпросмотр плана сдвинул робота: {q_before} -> {q_after}"
    )
    # В интерфейсе нет команд движения манипулятора и вызовов запрещённых API.
    forbidden_texts = ("Выполнить план", "Запустить план", "Servo", "Команда движения")
    body_text = str(browser.eval("document.body.innerText"))
    for text in forbidden_texts:
        assert text not in body_text, f"В интерфейсе найдена команда движения: {text}"
    network_log = browser.state().get("network_log", [])
    for entry in network_log:
        method = str(entry.get("method", "")).upper()
        path = str(entry.get("path", ""))
        if path.startswith("/api/v1/motion") or path.startswith("/api/v1/servo"):
            raise AssertionError(f"Интерфейс обратился к управлению движением: {entry}")
        if re.search(r"/api/v1/trajectories/[^/]+/execute", path):
            raise AssertionError(f"Интерфейс попытался исполнить траекторию: {entry}")
        if "/api/v1/positions" in path and method != "GET":
            raise AssertionError(f"Интерфейс изменил позиции: {entry}")
    # RViz-конфигурация сохраняет предпросмотр плана (если RViz предусмотрен).
    rviz_config = (
        viewer_stack.ws.install
        / "iiwa_config"
        / "share"
        / "iiwa_config"
        / "config"
        / "rviz"
        / "rviz_moveit.rviz"
    )
    text = rviz_config.read_text(encoding="utf-8")
    assert "Trajectory Topic: /display_planned_path" in text
    assert "moveit_rviz_plugin/MotionPlanning" in text

    # Запрет управляющих операций на мосту чтения сцены и защита ресурсов.
    bridge_url = f"ws://127.0.0.1:{viewer_stack.viz_port}/ws/gzweb"
    with ws_connect(bridge_url, open_timeout=5, close_timeout=2, max_size=20 * 1024 * 1024) as ws:
        ws.send("protos,,,")
        protos = ws.recv(timeout=5)
        assert isinstance(protos, (bytes, bytearray)) and b"package gz.msgs" in protos
    with ws_connect(bridge_url, open_timeout=5, close_timeout=2, max_size=20 * 1024 * 1024) as ws:
        ws.send("pub_in,/cmd_vel,gz.msgs.Double,0")
        with pytest.raises(ConnectionClosed) as closed:
            ws.recv(timeout=5)
        assert closed.value.rcvd is not None and closed.value.rcvd.code == 1008
        assert CYRILLIC.search(str(closed.value.rcvd.reason))
    with ws_connect(bridge_url, open_timeout=5, close_timeout=2, max_size=20 * 1024 * 1024) as ws:
        ws.send("asset,,,package://iiwa_config/../../etc/passwd")
        response = ws.recv(timeout=5)
        assert isinstance(response, (bytes, bytearray))
        assert b"asset_not_found" in response and b"root:" not in response
        ws.send("asset,,,package://iiwa_description/meshes/tools/patron.dae")
        asset = ws.recv(timeout=10)
        assert isinstance(asset, (bytes, bytearray))
        assert asset.startswith(b"asset,package://iiwa_description/meshes/tools/patron.dae,")
        assert b"COLLADA" in asset
        ws.send("asset,,,package://iiwa_description/meshes/environment/TableFrame.obj")
        obj_asset = ws.recv(timeout=10)
        assert isinstance(obj_asset, (bytes, bytearray))
        assert b"gz.msgs.StringMsg" in obj_asset and b"#OBJ" in obj_asset
    with ws_connect(bridge_url, open_timeout=5, close_timeout=2, max_size=20 * 1024 * 1024) as ws:
        ws.send("sub,/world/workspace/control,,")
        with pytest.raises(ConnectionClosed) as closed:
            ws.recv(timeout=5)
        assert closed.value.rcvd is not None and closed.value.rcvd.code == 1008

    # Потеря связи: сервер визуализации останавливается, страница не закрывается.
    assert viewer_stack.viz is not None
    page_token = browser.state()["page_token"]
    snapshot_before = int(browser.state()["snapshot_requests"])
    mutations_before = int(browser.state()["mutation_count"])
    viewer_stack.viz.stop()
    disconnected = browser.wait_until(
        lambda st: isinstance(st, dict)
        and st.get("connection") in ("disconnected", "reconnecting")
        and st.get("stale") is True,
        timeout=20.0,
        message="показ разрыва связи и устаревших данных",
    )
    assert CYRILLIC.search(str(disconnected.get("last_message", ""))), disconnected
    conn_text = str(browser.eval("document.querySelector('#connection-status').innerText"))
    assert "Связь потеряна" in conn_text or "Восстановление" in conn_text, conn_text
    stale_visible = browser.eval(
        "document.querySelector('#stale-indicator').getAttribute('data-visible')"
    )
    assert stale_visible == "true", stale_visible
    stale_text = str(browser.eval("document.querySelector('#stale-indicator').innerText"))
    assert "устарев" in stale_text.lower() or "Устарев" in stale_text, stale_text

    # Попытка мутации в разрыве не ставится в очередь и не повторяется.
    queued_attempt = browser.eval(
        "window.__viewer.moveObject('viewer_box_disconnected', "
        "{x:0.1, y:0.1, z:1.0, a:0.0, b:0.0, c:0.0})"
    )
    assert isinstance(queued_attempt, dict) and queued_attempt.get("success") is False, queued_attempt
    assert queued_attempt.get("code") in ("NO_CONNECTION", "API_UNAVAILABLE"), queued_attempt
    assert CYRILLIC.search(str(queued_attempt.get("message", ""))), queued_attempt
    assert int(browser.state()["pending_mutations"]) == 0
    assert int(browser.state()["mutation_count"]) == mutations_before

    # Восстановление: сервер поднимается заново, страница переподключается,
    # запрашивает новый снимок и не повторяет отклонённую мутацию.
    health = viewer_stack.start_viz()
    assert health["gz_launch"]["ready"] is True
    recovered = browser.wait_until(
        lambda st: isinstance(st, dict)
        and st.get("connection") == "connected"
        and st.get("stale") is False
        and int(st.get("snapshot_requests", 0)) > snapshot_before,
        timeout=35.0,
        message="восстановление связи и новый снимок",
    )
    assert recovered["page_token"] == page_token, "Переподключение перезагрузило страницу"
    assert int(recovered["mutation_count"]) == mutations_before, (
        "Переподключение повторно отправило или добавило мутацию"
    )
    assert int(recovered["pending_mutations"]) == 0, recovered
    assert recovered.get("last_snapshot_reason") in (
        "reconnect",
        "recovered",
        "connect",
    ), recovered.get("last_snapshot_reason")
    assert "Связь установлена" in str(
        browser.eval("document.querySelector('#connection-status').innerText")
    )
    assert browser.eval(
        "document.querySelector('#stale-indicator').getAttribute('data-visible')"
    ) == "false"
    # После восстановления модель снова загружена и доступна.
    browser.wait_until(
        lambda st: isinstance(st, dict)
        and st.get("models", {}).get("robot_loaded") is True
        and st.get("models", {}).get("patron_loaded") is True,
        timeout=30.0,
        message="повторная загрузка сцены после восстановления",
    )


# ---------------------------------------------------------------------------
# Интерактивность: время, выбор и перемещение объектов, ревизия и эпоха
# ---------------------------------------------------------------------------


def test_interactivity_time_controls_and_movable_object_sync(viewer_stack: ViewerStack) -> None:
    """«Интерактивность»: пауза/шаг/сброс/скорость и подтверждённое перемещение."""
    browser = viewer_stack.browser
    client = viewer_stack.client()
    assert browser is not None
    browser.wait_until(
        lambda st: isinstance(st, dict) and st.get("connection") == "connected",
        timeout=30.0,
        message="подключение клиента",
    )
    # Пауза реальной кнопкой интерфейса.
    browser.click("#btn-pause")
    paused = _wait_api(
        lambda: _sim_status(client)
        if _sim_status(client).get("status", _sim_status(client)).get("paused") is True
        else None,
        timeout=20.0,
        message="пауза симуляции через интерфейс",
    )
    assert paused is not None
    browser.wait_until(
        lambda st: isinstance(st, dict) and st.get("simulation", {}).get("paused") is True,
        timeout=10.0,
        message="отображение паузы в панели времени",
    )
    sim_time_before = float(_sim_status(client).get("status", {}).get("sim_time", 0.0))
    time.sleep(0.5)
    sim_time_after = float(_sim_status(client).get("status", {}).get("sim_time", 0.0))
    assert abs(sim_time_after - sim_time_before) < 0.05, "На паузе симуляционное время идёт"

    # Шаг ровно на такт.
    browser.click("#btn-step")
    step_status = _wait_api(
        lambda: (
            lambda st: st
            if float(st.get("status", st).get("sim_time", 0.0)) > sim_time_before + 0.0005
            else None
        )(_sim_status(client)),
        timeout=20.0,
        message="одиночный шаг симуляции",
    )
    assert step_status["status"]["sim_time"] > sim_time_before, step_status

    # Продолжение.
    browser.click("#btn-resume")
    _wait_api(
        lambda: _sim_status(client)
        if _sim_status(client).get("status", _sim_status(client)).get("paused") is False
        else None,
        timeout=20.0,
        message="продолжение симуляции",
    )

    # Скорость.
    browser.set_input("#speed-input", "0.5")
    browser.click("#btn-speed")
    speed_status = _wait_api(
        lambda: (
            lambda st: st
            if abs(float(st.get("status", st).get("speed_factor", 0.0)) - 0.5) < 1e-3
            else None
        )(_sim_status(client)),
        timeout=20.0,
        message="изменение скорости симуляции",
    )
    assert abs(speed_status["status"]["speed_factor"] - 0.5) < 1e-3
    browser.wait_until(
        lambda st: isinstance(st, dict)
        and abs(float(st.get("simulation", {}).get("speed_factor", 0.0)) - 0.5) < 1e-3,
        timeout=10.0,
        message="скорость в панели времени",
    )
    # Возвращаем скорость 1.0, чтобы дальнейшие проверки шли штатно.
    browser.set_input("#speed-input", "1.0")
    browser.click("#btn-speed")
    _wait_api(
        lambda: (
            lambda st: st
            if abs(float(st.get("status", st).get("speed_factor", 1.0)) - 1.0) < 1e-3
            else None
        )(_sim_status(client)),
        timeout=20.0,
        message="возврат скорости 1.0",
    )

    # Сброс мира: эпоха увеличивается, интерфейс запрашивает новый снимок.
    before_reset = _sim_status(client)["status"]
    snapshots_before_reset = int(browser.state()["snapshot_requests"])
    assert browser.eval("document.querySelector('#btn-reset').disabled") is False, browser.state()
    browser.click("#btn-reset")
    try:
        reset_status = _wait_api(
            lambda: (
                lambda st: st
                if int(st.get("status", st).get("epoch", 0)) > int(before_reset["epoch"])
                else None
            )(_sim_status(client)),
            timeout=30.0,
            message="сброс мира и рост эпохи",
        )
    except AssertionError as exc:
        raise AssertionError(f"{exc}; состояние интерфейса: {json.dumps(browser.state(), ensure_ascii=False)[:2500]}") from exc
    after_reset = reset_status["status"]
    browser.wait_until(
        lambda st: isinstance(st, dict)
        and int(st.get("snapshot_requests", 0)) > snapshots_before_reset
        and int(st.get("simulation", {}).get("epoch", 0)) == int(after_reset["epoch"]),
        timeout=20.0,
        message="новый снимок после сброса мира",
    )
    # После сброса мира симулятор заново согласует Gazebo и Planning Scene.
    _wait_api(
        lambda: (
            (lambda st: st if st.get("status", st).get("consistent") is True else None)
            (_sim_status(client))
        ),
        timeout=25.0,
        message="согласованность сцены после сброса мира",
    )

    # Создаём разрешённый подвижный объект и закреплённый объект-приманку.
    object_id = f"viewer_box_{uuid.uuid4().hex[:6]}"
    start_pose = {"x": 0.35, "y": 0.30, "z": 0.25, "a": 0.0, "b": 0.0, "c": 0.0}
    created = _create_object(client, object_id, start_pose, is_static=False)
    assert created["object"]["id"] == object_id
    snapshot = _wait_api(
        lambda: _object_by_id(client, object_id),
        timeout=20.0,
        message="появление подвижного объекта в снимке",
    )
    assert snapshot is not None
    # В браузере появляется модель объекта из scene/info; ждём снимок UI.
    browser.eval("window.__viewer.requestSnapshot('manual')")
    browser.wait_until(
        lambda st: isinstance(st, dict)
        and st.get("objects", {}).get(object_id, {}).get("draggable") is True
        and st.get("objects", {}).get(object_id, {}).get("scene_present") is True,
        timeout=20.0,
        message="отображение подвижного объекта в сцене",
    )
    # Принудительно обновляем снимок, чтобы ревизия/эпоха были свежими.
    browser.eval("window.__viewer.requestSnapshot('manual')")
    browser.wait_until(
        lambda st: isinstance(st, dict)
        and st.get("simulation", {}).get("revision", -1) == int(created["revision"]),
        timeout=15.0,
        message="ревизия снимка после создания объекта",
    )

    # Устаревший токен ревизии/эпохи отклоняется без отправки мутации.
    mutations_before_stale = int(browser.state()["mutation_count"])
    stale_result = browser.eval(
        "window.__viewer.moveObject("
        f"{json.dumps(object_id)}, "
        "{x:0.4, y:0.15, z:1.05, a:0.0, b:0.0, c:0.0}, "
        "{expected_revision: 1, expected_epoch: 1})"
    )
    assert isinstance(stale_result, dict) and stale_result.get("success") is False, stale_result
    assert stale_result.get("code") in ("STALE_SCENE_REVISION", "STALE_SCENE_EPOCH"), stale_result
    assert CYRILLIC.search(str(stale_result.get("message", ""))), stale_result
    assert int(browser.state()["mutation_count"]) == mutations_before_stale
    # Восстанавливаем свежий снимок после намеренно устаревшего токена.
    browser.eval("window.__viewer.requestSnapshot('manual')")
    browser.wait_until(
        lambda st: isinstance(st, dict)
        and st.get("simulation", {}).get("revision", -1) == int(created["revision"]),
        timeout=15.0,
        message="восстановление свежего снимка после устаревшего токена",
    )

    # Перетаскивание разрешённого объекта настоящим вводом мыши.
    # Сбрасываем вид кнопкой интерфейса после манипуляций обзора.
    browser.click("#btn-reset-view")
    time.sleep(0.3)
    point = browser.eval(
        f"window.__viewer.projectObject({json.dumps(object_id)})"
    )
    assert point and point.get("visible"), f"Объект не виден на canvas: {point}"
    x0, y0 = float(point["x"]), float(point["y"])
    browser.drag(x0, y0, x0, y0 + 20)
    try:
        move_result = _wait_api(
            lambda: (
                (lambda st: st["last_mutation"])
                (browser.state())
                if browser.state()
                and browser.state().get("last_mutation")
                and browser.state()["last_mutation"].get("action") == "object_move"
                and browser.state()["last_mutation"].get("id") == object_id
                else None
            ),
            timeout=25.0,
            message="подтверждение перемещения объекта из браузера",
        )
    except AssertionError as exc:
        raise AssertionError(
            f"{exc}; объект {object_id}, точка {point}; состояние: "
            f"{json.dumps(browser.state(), ensure_ascii=False)[:4000]}"
        ) from exc
    assert move_result["token_confirmed"] is True, move_result
    assert int(move_result["after_revision"]) == int(move_result["before_revision"]) + 1, move_result
    assert int(move_result["after_epoch"]) == int(move_result["before_epoch"]), move_result
    assert move_result["consistent"] is True, move_result
    assert move_result["message"] and CYRILLIC.search(move_result["message"]), move_result
    # Независимая проверка через API: объект на новой позе, сцена согласована.
    moved_obj = _wait_api(
        lambda: (
            (lambda obj: obj if obj and _pose_distance(obj, snapshot) > 0.01 else None)
            (_object_by_id(client, object_id))
        ),
        timeout=20.0,
        message="новая поза объекта в снимке API",
    )
    assert moved_obj is not None
    assert _pose_distance(moved_obj, snapshot) > 0.01, (
        "Объект не переместился в снимке Planning Scene"
    )
    scene_after = _scene_objects(client)
    assert scene_after["consistent"] is True
    assert int(scene_after["revision"]) == int(move_result["after_revision"]), (
        scene_after,
        move_result,
    )
    assert int(scene_after["epoch"]) == int(move_result["after_epoch"]), (scene_after, move_result)

    # Подтверждение в Gazebo: поза сущности совпадает с новой позой API + база.
    base = {"x": -0.25, "y": 0.0, "z": 0.79}
    expected_gz = {
        "x": _pose_position(moved_obj)[0] + base["x"],
        "y": _pose_position(moved_obj)[1] + base["y"],
        "z": _pose_position(moved_obj)[2] + base["z"],
    }
    gz_pose = _read_gazebo_pose(viewer_stack, "workspace", moved_obj["gazebo_name"])
    assert gz_pose is not None, f"В Gazebo нет сущности {moved_obj['gazebo_name']}"
    gz_pos = gz_pose["position"]
    gz_distance = math.sqrt(
        sum((float(gz_pos[key]) - expected_gz[key]) ** 2 for key in ("x", "y", "z"))
    )
    assert gz_distance < 0.02, f"Gazebo не подтвердил позу: {gz_pose} против {expected_gz}"

    # Подтверждение в Planning Scene: коллизия в новой точке и свободно в старой.
    body_new = {
        "expected_revision": int(moved_obj_versions := int(scene_after["revision"])),
        "expected_epoch": int(scene_after["epoch"]),
        "radius": 0.02,
        "poses": [
            {
                "x": _pose_position(moved_obj)[0],
                "y": _pose_position(moved_obj)[1],
                "z": _pose_position(moved_obj)[2],
                "a": 0.0,
                "b": 0.0,
                "c": 0.0,
            }
        ],
    }
    collided = _api_request(client, "POST", "/api/v1/scene/collision", body_new, timeout=20.0)
    assert collided.status_code == 200, collided.text
    collided_data = collided.json()
    assert collided_data.get("collided") is True, collided_data
    assert collided_data.get("collision_object_id") == object_id, collided_data
    body_old = dict(body_new)
    body_old["poses"] = [
        {
            "x": _pose_position(snapshot)[0],
            "y": _pose_position(snapshot)[1],
            "z": _pose_position(snapshot)[2],
            "a": 0.0,
            "b": 0.0,
            "c": 0.0,
        }
    ]
    free_old = _api_request(client, "POST", "/api/v1/scene/collision", body_old, timeout=20.0)
    assert free_old.status_code == 200, free_old.text
    assert free_old.json().get("collided") is False, free_old.json()

    # Закреплённый робот недоступен для перетаскивания: реальное перетаскивание
    # по экранной проекции модели не создаёт мутаций и не меняет позу.
    mutation_count = int(browser.state()["mutation_count"])
    robot_point = browser.eval("window.__viewer.projectEntity('iiwa7')")
    assert robot_point and robot_point.get("visible"), robot_point
    robot_pose_before = browser.state()["robot_pose"]["link7_local"]
    browser.drag(
        float(robot_point["x"]),
        float(robot_point["y"]),
        float(robot_point["x"]) + 60,
        float(robot_point["y"]) + 30,
    )
    time.sleep(0.6)
    state = browser.state()
    assert int(state["mutation_count"]) == mutation_count, (
        "Закреплённый робот не должен перемещаться мышью"
    )
    assert state["object_protected_attempts"] >= 1, state
    assert CYRILLIC.search(str(state.get("last_message", ""))), state.get("last_message")
    assert state["robot_pose"]["link7_local"]["position"] == robot_pose_before["position"]
    # Прямой вызов защищённого объекта также отклоняется русской причиной.
    protected = browser.eval(
        "window.__viewer.moveObject('collaborative_robot_table', "
        "{x:0.0, y:0.0, z:0.0, a:0.0, b:0.0, c:0.0})"
    )
    assert isinstance(protected, dict) and protected.get("success") is False, protected
    assert protected.get("code") == "OBJECT_PROTECTED", protected
    assert CYRILLIC.search(str(protected.get("message", ""))), protected


