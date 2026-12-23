"""Контрактные тесты этапа 12: версионированный REST API /api/v1 и WebSocket.

Проверяются сценарии спецификации robot-api на реальной изолированной
симуляции Gazebo Harmonic с motion_manager:=true, двумя RGB-D камерами,
отдельным ROS_DOMAIN_ID и GZ_PARTITION:
- «Контракт v1»: старые маршруты возвращают 404, /api/v1/robot/pose — реальную
  позу TCP с frame_id и временем; каталог всех 14 групп, OpenAPI на русском,
  коды 422/404/409/503, отсутствие старых путей в OpenAPI.
- «Задачи»: отмена реально выполняющегося перемещения через tasks/{id}/cancel
  не выдаёт canceled до подтверждения остановки, затем подтверждённый canceled;
  при недоступном ROS возвращается явная ошибка 503 success=false.
- «Приоритет»: в LOCKED исполнение motion/trajectory/servo получает 409
  MOTION_LOCKED, телеметрия читается; реконнект и перезапуск API не снимают
  защёлку; stop/stop-and-lock не требуют task_id и принимаются в LOCKED.
- «Потоки»: несколько WebSocket-клиентов, медленный клиент отключается,
  остальные получают свежие кадры без накопления; кадры камер RGB PNG,
  глубина float32 little-endian в метрах, точки XYZ float32; потеря
  Servo-соединения и отказ HTTP приводят к останову Motion Manager;
  устаревшие и повторные sequence отклоняются; защёлка не снимается.
"""

from __future__ import annotations

import base64
import json
import math
import os
import re
import signal
import socket
import struct
import subprocess
import threading
import time
import uuid
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Iterable, Optional

import httpx
import numpy as np
import pytest
import yaml
from websockets.exceptions import ConnectionClosed
from websockets.sync.client import connect as ws_connect


REPO = Path(__file__).resolve().parents[2]
SRC = REPO / "src"
CYRILLIC = re.compile(r"[А-Яа-яЁё]")
READY_MARKER = "Готовность симуляции Gazebo подтверждена"
JOINTS = [f"joint{i}" for i in range(1, 8)]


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


def _colcon_build(root: Path, packages: list[str], timeout: int = 900) -> InstalledWorkspace:
    """Собирает пакеты colcon в отдельный префикс при отсутствии штатного install."""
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
    root = tmp_path_factory.mktemp("robot_api_ws")
    workdir = root / "workdir"
    home = root / "home"
    workdir.mkdir()
    home.mkdir()
    workspace_install = REPO / "install"
    required = [
        workspace_install / "setup.bash",
        workspace_install / "iiwa_web" / "lib" / "iiwa_web" / "iiwa_web_server",
        workspace_install
        / "iiwa_config"
        / "share"
        / "iiwa_config"
        / "config"
        / "setting.yaml",
        workspace_install
        / "iiwa_planning"
        / "lib"
        / "iiwa_planning"
        / "motion_manager",
        workspace_install
        / "iiwa_msgs"
        / "lib"
        / "python3.12"
        / "site-packages"
        / "iiwa_msgs"
        / "srv"
        / "_submit_motion_task.py",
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
    """Создаёт профиль настроек с двумя включёнными камерами без Foxglove/web."""
    source = ws.install / "iiwa_config" / "share" / "iiwa_config" / "config" / "setting.yaml"
    assert source.is_file(), f"Нет установленного профиля настроек: {source}"
    data = yaml.safe_load(source.read_text(encoding="utf-8"))
    data.pop("profile", None)
    data["foxglove"]["enabled"] = False
    data["web"]["enabled"] = False
    data["digital_twin"]["gazebo"]["cameras"] = [
        {
            "path": "pkg://iiwa_config/config/cameras/d455_top.yaml",
            "enabled": True,
            "points_enabled": True,
        },
        {
            "path": "pkg://iiwa_config/config/cameras/d455_hand.yaml",
            "enabled": True,
            "points_enabled": True,
        },
    ]
    target.write_text(yaml.safe_dump(data, allow_unicode=True), encoding="utf-8")
    return target


def _session_env(ws: InstalledWorkspace, prefix: str = "stage12") -> tuple[dict[str, str], str, str, str]:
    """Уникальные ROS_DOMAIN_ID публичного графа, домен привода и GZ_PARTITION."""
    suffix = uuid.uuid4().hex[:10]
    public_domain = 140 + (uuid.uuid4().int % 50)
    drive_domain = 40 + (uuid.uuid4().int % 60)
    if drive_domain == public_domain:
        drive_domain = (drive_domain + 1) % 232
    partition = f"iiwa7_{prefix}_{suffix}"
    env = _clean_env(ws.home)
    env.update(
        {
            "ROS_DOMAIN_ID": str(public_domain),
            "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
            "GZ_PARTITION": partition,
        }
    )
    return env, str(public_domain), str(drive_domain), partition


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


def _terminate_process_group(proc: subprocess.Popen, handle, timeout: float = 8.0) -> None:
    """Завершает группу процесса запуска и закрывает журнал."""
    if proc.poll() is None:
        try:
            os.killpg(proc.pid, signal.SIGINT)
        except ProcessLookupError:
            pass
        try:
            proc.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(proc.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                proc.wait(timeout=5.0)
    try:
        handle.close()
    except Exception:
        pass


class StackSession:
    """Изолированная симуляция Gazebo с Motion Manager и камерами."""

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
        self.env, self.domain, _, self.partition = _session_env(ws, "stage12_stack")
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
        """Возвращает текст журнала запуска сессии."""
        try:
            return self.log_path.read_text(encoding="utf-8", errors="replace")
        except FileNotFoundError:
            return ""

    def wait_for_ready(self, timeout: float = 70.0) -> str:
        """Ждёт подтверждения готовности симуляции Gazebo."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            text = self.log_text()
            if READY_MARKER in text:
                return text
            if self.proc.poll() is not None:
                raise AssertionError(
                    "Запуск изолированной симуляции завершился до готовности.\n"
                    f"Код возврата: {self.proc.returncode}\nЖурнал:\n{text[-8000:]}"
                )
            time.sleep(0.25)
        raise AssertionError(
            "Симуляция не подтвердила готовность за отведённое время.\n"
            f"Журнал:\n{self.log_text()[-8000:]}"
        )

    def stop(self) -> None:
        """Останавливает сессию и проверяет отсутствие оставшихся процессов."""
        _terminate_process_group(self.proc, self._log_handle)
        remaining = _wait_no_marker_pids(self.partition)
        assert not remaining, (
            f"После остановки остались процессы сессии: {remaining}\n"
            f"Журнал:\n{self.log_text()[-5000:]}"
        )


class ApiServer:
    """Управляемый процесс iiwa_web_server с перезапуском на том же порту."""

    def __init__(self, ws: InstalledWorkspace, env: dict[str, str], log_path: Path, wait_timeout: float = 1.0) -> None:
        self.ws = ws
        self.env = dict(env)
        self.log_path = log_path
        self.wait_timeout = float(wait_timeout)
        self.port = _free_port()
        self.base_url = f"http://127.0.0.1:{self.port}"
        self.ws_url = f"ws://127.0.0.1:{self.port}"
        self.proc: Optional[subprocess.Popen] = None
        self._log_handle = None
        self._log_counter = 0

    def _run_log(self) -> Path:
        self._log_counter += 1
        path = self.log_path.with_name(f"{self.log_path.stem}_{self._log_counter}.log")
        return path

    def start(self, timeout: float = 25.0) -> None:
        """Запускает сервер и ждёт /openapi.json."""
        log_path = self._run_log()
        self.current_log = log_path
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
            f"-p service_wait_timeout:={self.wait_timeout}"
        )
        self._log_handle = open(log_path, "w", encoding="utf-8")
        self.proc = subprocess.Popen(
            ["bash", "--noprofile", "--norc", "-c", command],
            cwd=self.ws.workdir,
            env=self.env,
            stdout=self._log_handle,
            stderr=subprocess.STDOUT,
            start_new_session=True,
            text=True,
        )
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.proc.poll() is not None:
                text = log_path.read_text(encoding="utf-8", errors="replace")
                raise AssertionError(
                    f"Веб-сервер завершился до готовности (код {self.proc.returncode}).\n{text[-5000:]}"
                )
            try:
                response = httpx.get(f"{self.base_url}/openapi.json", timeout=1.0)
                if response.status_code == 200:
                    return
            except Exception:
                pass
            time.sleep(0.15)
        text = log_path.read_text(encoding="utf-8", errors="replace") if log_path.exists() else ""
        raise AssertionError(f"Веб-сервер не ответил на /openapi.json.\n{text[-5000:]}")

    def stop(self, *, force: bool = False) -> None:
        """Останавливает процесс сервера."""
        if self.proc is not None:
            if force:
                try:
                    os.killpg(self.proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                try:
                    self.proc.wait(timeout=5.0)
                except Exception:
                    pass
            else:
                _terminate_process_group(self.proc, self._log_handle, timeout=5.0)
                self.proc = None
                self._log_handle = None
                # Порт освобождается почти мгновенно; даём ядру закрыть сокет.
                deadline = time.monotonic() + 5.0
                while time.monotonic() < deadline:
                    try:
                        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
                            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                            sock.bind(("127.0.0.1", self.port))
                        return
                    except OSError:
                        time.sleep(0.1)
                return
            self.proc = None
            if self._log_handle is not None:
                try:
                    self._log_handle.close()
                except Exception:
                    pass
                self._log_handle = None
        time.sleep(0.3)

    def restart(self) -> None:
        """Перезапускает API на том же порту с тем же ROS-окружением."""
        self.stop()
        self.start()


class ApiClient:
    """Небольшой HTTP-клиент с повторным использованием соединения."""

    def __init__(self, base_url: str, timeout: float = 40.0) -> None:
        self.base_url = base_url.rstrip("/")
        self.timeout = timeout

    def request(self, method: str, path: str, *, json_body: Any = None, params: Any = None, timeout: Optional[float] = None):
        kwargs: dict[str, Any] = {"timeout": timeout or self.timeout}
        if json_body is not None:
            kwargs["json"] = json_body
        if params is not None:
            kwargs["params"] = params
        return httpx.request(method, f"{self.base_url}{path}", **kwargs)

    def get(self, path: str, **kwargs):
        return self.request("GET", path, **kwargs)

    def post(self, path: str, json_body: Any = None, **kwargs):
        return self.request("POST", path, json_body=json_body, **kwargs)

    def put(self, path: str, json_body: Any = None, **kwargs):
        return self.request("PUT", path, json_body=json_body, **kwargs)

    def delete(self, path: str, **kwargs):
        return self.request("DELETE", path, **kwargs)


@pytest.fixture(scope="module")
def stack_and_api(
    installed_workspace: InstalledWorkspace, tmp_path_factory: pytest.TempPathFactory
):
    """Одна изолированная симуляция и управляемый API-сервер на модуль тестов."""
    tmp = tmp_path_factory.mktemp("robot_api_stack")
    setting = _write_setting(installed_workspace, tmp / "setting.yaml")
    _env, _public_domain, drive_domain, _partition = _session_env(installed_workspace, "stage12_stack")
    session = StackSession.__new__(StackSession)
    session.ws = installed_workspace
    session.setting = setting
    session.timeout = 30.0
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
        f"runtime_viewer:=headless rviz:=false simulation_timeout:=30 "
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
    api = ApiServer(installed_workspace, session.env, tmp / "api.log", wait_timeout=5.0)
    try:
        session.wait_for_ready(timeout=80.0)
        api.start()
        client = ApiClient(api.base_url)
        _wait_stack_ready(client, timeout=120.0)
        yield session, api, client
    finally:
        try:
            api.stop()
        finally:
            session.stop()


@pytest.fixture(scope="module")
def api_without_ros(
    installed_workspace: InstalledWorkspace, tmp_path_factory: pytest.TempPathFactory
):
    """Отдельный API-процесс в домене без ROS-узлов для проверки кодов 503."""
    tmp = tmp_path_factory.mktemp("robot_api_no_ros")
    env = _clean_env(installed_workspace.home)
    unused_domain = 232 if int(os.environ.get("ROS_DOMAIN_ID", "0") or 0) != 232 else 231
    env.update(
        {
            "ROS_DOMAIN_ID": str(unused_domain),
            "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
            "GZ_PARTITION": f"iiwa7_stage12_no_ros_{uuid.uuid4().hex[:8]}",
        }
    )
    server = ApiServer(installed_workspace, env, tmp / "api_no_ros.log", wait_timeout=0.2)
    server.start()
    try:
        yield ApiClient(server.base_url, timeout=15.0), server
    finally:
        server.stop()


# ---------------------------------------------------------------------------
# Общие проверки и помощники
# ---------------------------------------------------------------------------


def _assert_cyrillic(text: Any) -> None:
    """Проверяет наличие русских букв в строке."""
    assert isinstance(text, str) and CYRILLIC.search(text or ""), f"Нет русской причины: {text!r}"


def _assert_error(response: httpx.Response, status: int, code: Optional[str] = None) -> dict:
    """Проверяет единый формат ошибки success=false, error.code, error.message."""
    assert response.status_code == status, (
        f"Ожидался HTTP {status}, получен {response.status_code}: {response.text[:1000]}"
    )
    data = response.json()
    assert data.get("success") is False, data
    assert isinstance(data.get("error"), dict), data
    assert data["error"].get("code"), data
    assert data["error"].get("message"), data
    _assert_cyrillic(data["error"]["message"])
    if code is not None:
        assert data["error"]["code"] == code, data
    if "task_id" in data:
        assert isinstance(data["task_id"], str) and data["task_id"]
    return data


def _wait_until(condition: Callable[[], Any], timeout: float = 30.0, step: float = 0.1, message: str = "условие") -> Any:
    """Повторяет проверку до истины или таймаута с диагностикой."""
    deadline = time.monotonic() + timeout
    last_error: Optional[Exception] = None
    last_value = None
    while time.monotonic() < deadline:
        try:
            value = condition()
            last_value = value
            if value:
                return value
        except Exception as exc:  # noqa: BLE001
            last_error = exc
        time.sleep(step)
    raise AssertionError(f"Не дождались {message}; последнее значение={last_value!r}, ошибка={last_error!r}")


def _wait_stack_ready(client: ApiClient, timeout: float = 120.0) -> None:
    """Ждёт готовности ROS-моста, Motion Manager, планировщика и камер."""
    deadline = time.monotonic() + timeout
    last: dict[str, Any] = {}
    while time.monotonic() < deadline:
        try:
            health = client.get("/api/v1/system/health", timeout=5.0)
            sim = client.get("/api/v1/simulation/status", timeout=5.0)
            motion = client.get("/api/v1/motion/status", timeout=5.0)
            pose = client.get("/api/v1/robot/pose", timeout=8.0)
            planners = client.get("/api/v1/planners", timeout=10.0)
            cameras = client.get("/api/v1/cameras", timeout=6.0)
            last = {
                "health": health.status_code,
                "sim": sim.status_code,
                "motion": motion.status_code,
                "pose": pose.status_code,
                "planners": planners.status_code,
                "cameras": cameras.status_code,
            }
            if all(code == 200 for code in last.values()):
                sim_data = sim.json()
                motion_data = motion.json()
                if (
                    sim_data.get("consistent")
                    and not sim_data.get("stale")
                    and int(sim_data.get("revision", 0)) > 0
                    and int(motion_data.get("revision", 0)) == int(sim_data.get("revision", 0))
                    and str(motion_data.get("state")) in ("IDLE", "READY")
                ):
                    cam_items = {item["id"]: item for item in cameras.json().get("cameras", [])}
                    if (
                        len(cam_items) >= 2
                        and cam_items.get("d455_top", {}).get("enabled")
                        and cam_items.get("d455_hand", {}).get("enabled")
                    ):
                        rgb = client.get("/api/v1/cameras/d455_top/rgb", timeout=12.0)
                        if rgb.status_code == 200:
                            return
        except Exception as exc:  # noqa: BLE001
            last["error"] = str(exc)
        time.sleep(0.5)
    raise AssertionError(f"API и симуляция не готовы за {timeout} с: {last}")


def _motion_status(client: ApiClient) -> dict:
    """Возвращает /api/v1/motion/status как JSON."""
    response = client.get("/api/v1/motion/status", timeout=10.0)
    assert response.status_code == 200, response.text
    return response.json()


def _robot_joints(client: ApiClient) -> list[float]:
    """Возвращает текущие положения суставов через API."""
    response = client.get("/api/v1/robot/joints", timeout=10.0)
    assert response.status_code == 200, response.text
    positions = response.json().get("positions", [])
    assert len(positions) == 7, positions
    return [float(v) for v in positions]


def _robot_pose(client: ApiClient, frame_id: str = "base_link") -> dict:
    """Возвращает позу TCP через API в удобном для тела запроса виде."""
    response = client.get("/api/v1/robot/pose", params={"frame_id": frame_id}, timeout=10.0)
    assert response.status_code == 200, response.text
    data = response.json()
    euler = data["orientation"]["euler_rad"]
    return {
        "x": float(data["position"]["x"]),
        "y": float(data["position"]["y"]),
        "z": float(data["position"]["z"]),
        "a": float(euler["a"]),
        "b": float(euler["b"]),
        "c": float(euler["c"]),
    }


def _task_get(client: ApiClient, task_id: str) -> dict:
    """Читает задачу через API."""
    response = client.get(f"/api/v1/tasks/{task_id}", timeout=10.0)
    assert response.status_code == 200, response.text
    return response.json()


def _wait_task(
    client: ApiClient,
    task_id: str,
    *,
    states: Iterable[str] = ("succeeded", "failed", "canceled"),
    timeout: float = 90.0,
) -> dict:
    """Ждёт задачу в одном из терминальных состояний с диагностикой."""
    expected = set(states)

    def check():
        data = _task_get(client, task_id)
        if data.get("state") in expected:
            return data
        return None

    try:
        return _wait_until(check, timeout=timeout, step=0.25, message=f"задачу {task_id}")
    except AssertionError:
        data = _task_get(client, task_id)
        result = client.get(f"/api/v1/tasks/{task_id}/result", timeout=10.0)
        raise AssertionError(
            f"Задача {task_id} не завершилась: task={data}, result={result.text[:1500]}"
        )


def _ensure_idle_unlocked(client: ApiClient, timeout: float = 40.0) -> None:
    """Приводит движение в IDLE без защёлки и паузы симуляции."""
    sim = client.get("/api/v1/simulation/status", timeout=10.0)
    if sim.status_code == 200 and sim.json().get("paused"):
        resume = client.post("/api/v1/simulation/resume", timeout=15.0)
        assert resume.status_code == 200, resume.text
    status = _motion_status(client)
    if status.get("state") in ("EXECUTING", "SERVO", "STOPPING", "PLANNING"):
        stop = client.post("/api/v1/motion/stop", json_body={"reason": "Подготовка теста"}, timeout=40.0)
        assert stop.status_code == 200, stop.text
    status = _motion_status(client)
    if status.get("locked") or status.get("state") == "LOCKED":
        reset = client.post("/api/v1/motion/reset", json_body={"reason": "Подготовка теста"}, timeout=45.0)
        assert reset.status_code == 200, reset.text
    status = _motion_status(client)
    if status.get("state") == "FAULT":
        reset = client.post("/api/v1/motion/reset", json_body={"reason": "Сброс FAULT"}, timeout=45.0)
        assert reset.status_code == 200, reset.text
    _wait_until(
        lambda: _motion_status(client).get("state") in ("IDLE", "READY"),
        timeout=timeout,
        step=0.15,
        message="IDLE после подготовки",
    )


def _clamp_joint_value(value: float) -> float:
    """Ограничивает положение сустава безопасным диапазоном."""
    return max(-2.8, min(2.8, float(value)))


def _trajectory_csv(points: list[tuple[float, list[float]]]) -> str:
    """Формирует CSV time_from_start + joint1…joint7."""
    lines = ["time_from_start," + ",".join(JOINTS)]
    for time_value, positions in points:
        lines.append(
            f"{float(time_value):.6f}," + ",".join(f"{float(v):.9f}" for v in positions)
        )
    return "\n".join(lines) + "\n"


def _import_csv(client: ApiClient, content: str, source: str = "web:test") -> str:
    """Импортирует CSV через REST и возвращает trajectory_id."""
    response = client.post(
        "/api/v1/trajectories/import",
        json_body={"format": "csv", "content": content, "source": source},
        timeout=40.0,
    )
    assert response.status_code == 200, response.text
    data = response.json()
    assert data.get("success") is True
    trajectory_id = data.get("trajectory_id")
    assert trajectory_id, data
    return str(trajectory_id)


# ---------------------------------------------------------------------------
# 1. Контракт v1 и OpenAPI
# ---------------------------------------------------------------------------

EXPECTED_CATALOG: dict[str, dict[str, list[str]]] = {
    "system": {
        "/api/v1/system/health": ["get"],
        "/api/v1/system/status": ["get"],
        "/api/v1/system/version": ["get"],
        "/api/v1/system/mode": ["get"],
        "/api/v1/system/diagnostics": ["get"],
    },
    "robot": {
        "/api/v1/robot/state": ["get"],
        "/api/v1/robot/joints": ["get"],
        "/api/v1/robot/velocities": ["get"],
        "/api/v1/robot/efforts": ["get"],
        "/api/v1/robot/pose": ["get"],
        "/api/v1/robot/limits": ["get"],
        "/api/v1/robot/frames": ["get"],
        "/api/v1/robot/controllers": ["get"],
    },
    "motion": {
        "/api/v1/motion/joints": ["post"],
        "/api/v1/motion/pose": ["post"],
        "/api/v1/motion/relative": ["post"],
        "/api/v1/motion/named": ["post"],
        "/api/v1/motion/cartesian": ["post"],
        "/api/v1/motion/circular": ["post"],
        "/api/v1/motion/sequence": ["post"],
        "/api/v1/motion/parallel": ["post"],
        "/api/v1/motion/stop": ["post"],
        "/api/v1/motion/stop-and-lock": ["post"],
        "/api/v1/motion/reset": ["post"],
        "/api/v1/motion/status": ["get"],
        "/api/v1/motion/stop/status": ["get"],
    },
    "planners": {
        "/api/v1/planners": ["get"],
        "/api/v1/planners/pipelines": ["get"],
        "/api/v1/planners/{planner_id}": ["get"],
        "/api/v1/planners/{planner_id}/parameters": ["get"],
        "/api/v1/planners/{planner_id}/capabilities": ["get"],
    },
    "kinematics": {
        "/api/v1/kinematics/fk": ["post"],
        "/api/v1/kinematics/ik": ["post"],
        "/api/v1/kinematics/reachability": ["post"],
        "/api/v1/kinematics/jacobian": ["post"],
        "/api/v1/kinematics/singularity": ["post"],
        "/api/v1/kinematics/transform": ["post"],
    },
    "servo": {
        "/api/v1/servo/start": ["post"],
        "/api/v1/servo/stop": ["post"],
        "/api/v1/servo/joints": ["post"],
        "/api/v1/servo/twist": ["post"],
        "/api/v1/servo/pose": ["post"],
        "/api/v1/servo/status": ["get"],
    },
    "trajectories": {
        "/api/v1/trajectories": ["get"],
        "/api/v1/trajectories/{trajectory_id}": ["get", "delete"],
        "/api/v1/trajectories/{trajectory_id}/export": ["get"],
        "/api/v1/trajectories/import": ["post"],
        "/api/v1/trajectories/{trajectory_id}/validate": ["post"],
        "/api/v1/trajectories/{trajectory_id}/smooth": ["post"],
        "/api/v1/trajectories/{trajectory_id}/retime": ["post"],
        "/api/v1/trajectories/{trajectory_id}/execute": ["post"],
    },
    "scene": {
        "/api/v1/scene/attach": ["post"],
        "/api/v1/scene/detach": ["post"],
        "/api/v1/scene/collision": ["post"],
    },
    "scene-objects": {
        "/api/v1/scene/objects": ["get", "post"],
        "/api/v1/scene/objects/{object_id}": ["put", "patch", "delete"],
    },
    "simulation": {
        "/api/v1/simulation/status": ["get"],
        "/api/v1/simulation/objects": ["get", "post"],
        "/api/v1/simulation/pause": ["post"],
        "/api/v1/simulation/resume": ["post"],
        "/api/v1/simulation/reset": ["post"],
        "/api/v1/simulation/step": ["post"],
        "/api/v1/simulation/speed": ["post"],
        "/api/v1/simulation/objects/{object_id}": ["put", "delete"],
    },
    "cameras": {
        "/api/v1/cameras": ["get"],
        "/api/v1/cameras/{camera_id}/status": ["get"],
        "/api/v1/cameras/{camera_id}/rgb": ["get"],
        "/api/v1/cameras/{camera_id}/depth": ["get"],
        "/api/v1/cameras/{camera_id}/points": ["get"],
        "/api/v1/cameras/{camera_id}/info": ["get"],
        "/api/v1/cameras/{camera_id}/pose": ["get"],
        "/api/v1/cameras/{camera_id}/enable": ["post"],
        "/api/v1/cameras/{camera_id}/disable": ["post"],
    },
    "tools": {
        "/api/v1/tools": ["get"],
        "/api/v1/tools/active": ["get"],
        "/api/v1/tools/{tool_id}": ["get"],
        "/api/v1/tools/{tool_id}/tcp": ["get"],
    },
    "positions": {
        "/api/v1/positions": ["get", "post"],
        "/api/v1/positions/{name}": ["get", "put", "delete"],
        "/api/v1/positions/capture": ["post"],
    },
    "benchmarks": {
        "/api/v1/benchmarks/run": ["post"],
        "/api/v1/benchmarks": ["get"],
        "/api/v1/benchmarks/{series_id}": ["get"],
        "/api/v1/benchmarks/{series_id}/export": ["get"],
        "/api/v1/benchmarks/parameters": ["get"],
        "/api/v1/benchmarks/validate": ["post"],
        "/api/v1/benchmarks/scenes": ["get", "post"],
        "/api/v1/benchmarks/scenes/{scene_id}/versions/{version}": ["get"],
        "/api/v1/benchmarks/scenes/{scene_id}/versions": ["post"],
        "/api/v1/benchmarks/scenes/{scene_id}": ["get"],
        "/api/v1/benchmarks/experiments": ["get", "post"],
        "/api/v1/benchmarks/experiments/{experiment_id}": ["get"],
        "/api/v1/benchmarks/experiments/{experiment_id}/repeat": ["post"],
        "/api/v1/benchmarks/experiments/{experiment_id}/resume": ["post"],
        "/api/v1/benchmarks/experiments/{experiment_id}/runs": ["get"],
        "/api/v1/benchmarks/experiments/{experiment_id}/runs/{run_id}": ["get"],
        "/api/v1/benchmarks/experiments/{experiment_id}/runs/{run_id}/timeseries": ["get"],
        "/api/v1/benchmarks/experiments/{experiment_id}/runs/{run_id}/visualize": ["post"],
        "/api/v1/benchmarks/captures": ["get", "post"],
        "/api/v1/benchmarks/captures/{capture_id}": ["get", "delete"],
        "/api/v1/benchmarks/captures/{capture_id}/select": ["post"],
        "/api/v1/benchmarks/imports": ["post"],
        "/api/v1/benchmarks/sources": ["get"],
        "/api/v1/benchmarks/sources/{source_id}": ["get"],
        "/api/v1/benchmarks/analyses": ["post"],
        "/api/v1/benchmarks/analyses/{analysis_id}": ["get"],
        "/api/v1/benchmarks/analyses/{analysis_id}/tables/{name}": ["get"],
        "/api/v1/benchmarks/experiments/{experiment_id}/archive": ["get"],
        "/api/v1/benchmarks/{series_id}/archive": ["get"],
    },
    "tasks": {
        "/api/v1/tasks": ["get"],
        "/api/v1/tasks/{task_id}": ["get"],
        "/api/v1/tasks/{task_id}/result": ["get"],
        "/api/v1/tasks/{task_id}/cancel": ["post"],
    },
}


def test_01_contract_v1_old_routes_404_new_pose_and_openapi(
    stack_and_api, installed_workspace: InstalledWorkspace, api_without_ros
) -> None:
    """«Контракт v1»: старые пути → 404, новый pose — реальная поза, OpenAPI на русском."""
    _session, _api, client = stack_and_api
    no_ros, _server = api_without_ros

    # 1. Старые маршруты удалены без алиасов.
    for old_path in (
        "/robot/pose",
        "/robot/joint_states",
        "/robot/move/pose",
        "/robot/positions",
        "/trajectory/send",
        "/sequences/status",
        "/stop",
    ):
        response = client.get(old_path, timeout=5.0)
        _assert_error(response, 404)
        assert "не найден" in response.json()["error"]["message"].lower()

    # 2. Новый pose возвращает реальную позу TCP с frame_id и временем.
    response = client.get("/api/v1/robot/pose", timeout=15.0)
    assert response.status_code == 200, response.text
    data = response.json()
    assert data.get("success") is True
    assert data.get("frame_id") == "base_link"
    assert float(data.get("stamp", 0.0)) > 0.0
    assert data.get("link_name") == "tcp"
    for key in ("x", "y", "z"):
        assert math.isfinite(float(data["position"][key]))
    q = data["orientation"]["quaternion"]
    norm = math.sqrt(sum(float(q[k]) ** 2 for k in ("x", "y", "z", "w")))
    assert abs(norm - 1.0) < 1e-6, q
    euler = data["orientation"]["euler_rad"]
    for key in ("a", "b", "c"):
        assert math.isfinite(float(euler[key]))
    # Поза реально приходит из ROS: меняется при движении и согласована с FK/IK.
    assert data["stamp"] < 10000.0, "Метка времени похожа на системную эпоху, а не симуляционную"

    # 3. Версия v1, OpenAPI и Swagger доступны.
    openapi_response = client.get("/openapi.json", timeout=10.0)
    assert openapi_response.status_code == 200
    schema = openapi_response.json()
    docs = client.get("/docs", timeout=10.0)
    assert docs.status_code == 200
    assert "REST API" in schema["info"]["title"] and "iiwa" in schema["info"]["title"]
    _assert_cyrillic(schema["info"]["description"])

    # 4. Все 14 групп и каждая операция каталога присутствуют с русскими описаниями.
    paths = schema["paths"]
    assert "/robot/pose" not in paths
    for group, operations in EXPECTED_CATALOG.items():
        for path, methods in operations.items():
            assert path in paths, f"В OpenAPI отсутствует путь {path} группы {group}"
            for method in methods:
                assert method in paths[path], f"В OpenAPI отсутствует {method.upper()} {path}"
                operation = paths[path][method]
                assert operation.get("summary"), f"Нет summary у {method} {path}"
                assert operation.get("description"), f"Нет description у {method} {path}"
                _assert_cyrillic(operation["summary"])
                _assert_cyrillic(operation["description"])
                responses = operation.get("responses", {})
                success_key = "202" if method == "post" and path in {
                    "/api/v1/motion/joints",
                    "/api/v1/motion/pose",
                    "/api/v1/motion/relative",
                    "/api/v1/motion/named",
                    "/api/v1/motion/cartesian",
                    "/api/v1/motion/circular",
                    "/api/v1/motion/sequence",
                    "/api/v1/motion/parallel",
                    "/api/v1/trajectories/{trajectory_id}/execute",
                    "/api/v1/benchmarks/run",
                    "/api/v1/benchmarks/experiments",
                    "/api/v1/benchmarks/experiments/{experiment_id}/repeat",
                    "/api/v1/benchmarks/experiments/{experiment_id}/resume",
                } else "200"
                assert success_key in responses, f"Нет ответа {success_key} у {method} {path}"
                success_content = responses[success_key].get("content", {})
                assert "application/json" in success_content, f"Нет JSON-схемы у {method} {path}"
                assert success_content["application/json"].get("schema"), (
                    f"Нет схемы успешного ответа у {method} {path}"
                )
                # Ошибки: 422 применяется ко всем маршрутам группы, 503 тоже.
                for error_status in ("422", "503"):
                    assert error_status in responses, (
                        f"Нет описания ошибки {error_status} у {method} {path}"
                    )

    # 5. Схемы запросов/примеры на русском.
    components = schema.get("components", {}).get("schemas", {})
    assert "PoseInput" in components and "ErrorResponse" in components
    pose_schema = components["PoseInput"]
    example = pose_schema.get("example") or pose_schema.get("examples")
    assert example is not None, "У PoseInput нет примера"
    properties = pose_schema.get("properties", {})
    for field_name in ("x", "y", "z", "a", "b", "c"):
        assert field_name in properties
        _assert_cyrillic(properties[field_name].get("description", ""))
    motion_pose = schema["paths"]["/api/v1/motion/pose"]["post"]
    request_schema = motion_pose["requestBody"]["content"]["application/json"]["schema"]
    assert request_schema.get("$ref", "").endswith("/MotionPoseRequest")
    pose_model = components["MotionPoseRequest"]
    assert "target" in pose_model.get("properties", {})
    assert "frame_id" in pose_model.get("properties", {})
    _assert_cyrillic(pose_model.get("description", ""))
    error_props = components["ErrorResponse"]["properties"]
    _assert_cyrillic(error_props["error"].get("description", ""))
    assert "success" in error_props and "task_id" in error_props

    # 6. Все теги и маршруты проверяем в опубликованной схеме.
    assert schema["info"]["version"].startswith("1.")
    assert len(schema["tags"]) == len(EXPECTED_CATALOG) == 15
    assert {tag["name"] for tag in schema["tags"]} == set(EXPECTED_CATALOG)
    for tag in schema["tags"]:
        _assert_cyrillic(tag["description"])
    assert all(path.startswith("/api/v1/") for path in paths)
    text = json.dumps(schema, ensure_ascii=False)
    assert "/home/" not in text and "/opt/" not in text and "/tmp/" not in text
    assert sum(len(methods) for methods in paths.values()) == sum(
        len(methods)
        for operations in EXPECTED_CATALOG.values()
        for methods in operations.values()
    )

    # 7. Отключённый/недоступный ROS: явная ошибка 503 в едином формате, не ложный успех.
    for method, path, body in (
        ("GET", "/api/v1/system/health", None),
        ("GET", "/api/v1/robot/pose", None),
        ("POST", "/api/v1/motion/stop", {}),
        ("POST", "/api/v1/tasks/any-task/cancel", {}),
        ("GET", "/api/v1/tasks/any-task", None),
    ):
        resp = no_ros.request(method, path, json_body=body, timeout=10.0)
        _assert_error(resp, 503)
        assert "недоступ" in resp.json()["error"]["message"].lower() or "ros" in resp.json()["error"]["message"].lower()


# ---------------------------------------------------------------------------
# 2. Каталог system и robot
# ---------------------------------------------------------------------------


def test_02_catalog_system_and_robot(stack_and_api, api_without_ros) -> None:
    """Группы system и robot: успешный и отрицательный сценарий каждой операции."""
    _session, _api, client = stack_and_api
    no_ros, _server = api_without_ros

    system_ops = [
        ("/api/v1/system/health", {}),
        ("/api/v1/system/status", {}),
        ("/api/v1/system/version", {}),
        ("/api/v1/system/mode", {}),
        ("/api/v1/system/diagnostics", {}),
    ]
    for path, expectations in system_ops:
        response = client.get(path, timeout=20.0)
        assert response.status_code == 200, f"{path}: {response.text}"
        data = response.json()
        assert data.get("success") is True
        _assert_cyrillic(data.get("message"))
        if path.endswith("/health"):
            assert data.get("ros_connected") is True and data.get("api_version") == "v1"
        if path.endswith("/status"):
            assert "motion" in data and "simulation" in data
        if path.endswith("/version"):
            assert data.get("base_path") == "/api/v1"
        if path.endswith("/mode"):
            assert data.get("mode") == "simulation" and data.get("in_simulation") is True
        if path.endswith("/diagnostics"):
            assert "graph" in data and "tasks" in data and data["graph"]["topic_count"] > 0
        neg = no_ros.get(path, timeout=10.0)
        _assert_error(neg, 503)

    # robot: успешные сценарии.
    state = client.get("/api/v1/robot/state", timeout=15.0)
    assert state.status_code == 200, state.text
    state_data = state.json()
    assert state_data["success"] is True
    assert state_data["motion"]["state"] in ("IDLE", "READY", "LOCKED")
    assert len(state_data["joints"]["position"]) == 7
    assert state_data["units"]["position"] == "рад"
    assert float(state_data["stamp"]) > 0.0

    joints = client.get("/api/v1/robot/joints", timeout=15.0)
    assert joints.status_code == 200 and joints.json()["units"] == "рад"
    assert len(joints.json()["positions"]) == 7
    assert joints.json()["names"] == JOINTS

    velocities = client.get("/api/v1/robot/velocities", timeout=15.0)
    assert velocities.status_code == 200 and velocities.json()["units"] == "рад/с"
    assert len(velocities.json()["velocities"]) == 7

    efforts = client.get("/api/v1/robot/efforts", timeout=15.0)
    assert efforts.status_code == 200 and efforts.json()["units"] == "Н·м"

    pose = client.get("/api/v1/robot/pose", timeout=15.0)
    assert pose.status_code == 200 and pose.json()["frame_id"] == "base_link"

    limits = client.get("/api/v1/robot/limits", timeout=15.0)
    assert limits.status_code == 200, limits.text
    limits_data = limits.json()
    assert limits_data["success"] is True
    assert set(limits_data["joints"].keys()) == set(JOINTS)
    assert limits_data["joints"]["joint1"]["max_velocity"] > 0.0
    assert limits_data["units"]["position"] == "рад"

    frames = client.get("/api/v1/robot/frames", timeout=15.0)
    assert frames.status_code == 200, frames.text
    frames_data = frames.json()
    assert frames_data["success"] is True
    assert frames_data["base_frame"] == "base_link" and frames_data["tcp_frame"] == "tcp"
    frame_ids = {item["frame_id"] for item in frames_data["frames"]}
    assert "base_link" in frame_ids and "tcp" in frame_ids
    assert math.isfinite(float(frames_data["transform"]["position"]["z"]))

    controllers = client.get("/api/v1/robot/controllers", timeout=15.0)
    assert controllers.status_code == 200, controllers.text
    controller_names = {item["name"]: item for item in controllers.json()["controllers"]}
    assert "iiwa_arm_controller" in controller_names
    assert "joint_state_broadcaster" in controller_names
    assert controller_names["iiwa_arm_controller"]["state"] == "active"

    # robot: отрицательные сценарии.
    for path in (
        "/api/v1/robot/state",
        "/api/v1/robot/joints",
        "/api/v1/robot/velocities",
        "/api/v1/robot/efforts",
        "/api/v1/robot/limits",
        "/api/v1/robot/controllers",
    ):
        _assert_error(no_ros.get(path, timeout=10.0), 503)
    bad_pose = client.get("/api/v1/robot/pose", params={"frame_id": "no_such_frame"}, timeout=15.0)
    _assert_error(bad_pose, 404)
    bad_frames = client.get(
        "/api/v1/robot/frames", params={"child_frame": "no_such_frame"}, timeout=15.0
    )
    _assert_error(bad_frames, 404)


# ---------------------------------------------------------------------------
# 3. Каталог planners и kinematics
# ---------------------------------------------------------------------------


def test_03_catalog_planners_and_kinematics(stack_and_api, api_without_ros) -> None:
    """Группы planners и kinematics: успешный и отрицательный сценарий каждой операции."""
    _session, _api, client = stack_and_api
    no_ros, _server = api_without_ros

    planners = client.get("/api/v1/planners", timeout=15.0)
    assert planners.status_code == 200, planners.text
    planners_data = planners.json()
    assert planners_data["success"] is True
    ids = {item["id"] for item in planners_data["planners"]}
    assert {"ompl/RRTConnect", "pilz_industrial_motion_planner/PTP", "pilz_industrial_motion_planner/LIN", "pilz_industrial_motion_planner/CIRC", "pilz_industrial_motion_planner/SEQUENCE"} <= ids

    pipelines = client.get("/api/v1/planners/pipelines", timeout=15.0)
    assert pipelines.status_code == 200, pipelines.text
    pipeline_names = {item["name"] for item in pipelines.json()["pipelines"]}
    assert {"ompl", "pilz_industrial_motion_planner", "chomp", "stomp"} <= pipeline_names

    planner_one = client.get("/api/v1/planners/ompl/RRTConnect", timeout=15.0)
    assert planner_one.status_code == 200, planner_one.text
    assert planner_one.json()["planner"]["pipeline"] == "ompl"
    params = client.get("/api/v1/planners/ompl/RRTConnect/parameters", timeout=15.0)
    assert params.status_code == 200, params.text
    assert "planning" in params.json()["parameters"]
    caps = client.get("/api/v1/planners/ompl/RRTConnect/capabilities", timeout=15.0)
    assert caps.status_code == 200, caps.text
    assert "joints" in caps.json()["supported_goals"]
    seq_caps = client.get("/api/v1/planners/pilz_industrial_motion_planner/SEQUENCE/capabilities", timeout=15.0)
    assert seq_caps.status_code == 200 and seq_caps.json()["supports_sequence"] is True

    _assert_error(no_ros.get("/api/v1/planners", timeout=10.0), 503)
    _assert_error(no_ros.get("/api/v1/planners/pipelines", timeout=10.0), 503)
    for path in (
        "/api/v1/planners/ompl/NoSuchPlanner",
        "/api/v1/planners/ompl/NoSuchPlanner/parameters",
        "/api/v1/planners/ompl/NoSuchPlanner/capabilities",
    ):
        _assert_error(client.get(path, timeout=15.0), 404)

    # Подготавливаем несингулярную конфигурацию реальным движением Motion Manager.
    q0 = _ensure_ready_pose(client)
    fk = client.post(
        "/api/v1/kinematics/fk",
        json_body={"joints": q0, "link_name": "tcp", "frame_id": "base_link", "check_collisions": False},
        timeout=15.0,
    )
    assert fk.status_code == 200, fk.text
    fk_data = fk.json()
    assert fk_data["success"] is True and fk_data["frame_id"] == "base_link"
    target = {
        "x": fk_data["position"]["x"],
        "y": fk_data["position"]["y"],
        "z": fk_data["position"]["z"],
        "a": fk_data["orientation"]["euler_rad"]["a"],
        "b": fk_data["orientation"]["euler_rad"]["b"],
        "c": fk_data["orientation"]["euler_rad"]["c"],
    }
    ik = client.post(
        "/api/v1/kinematics/ik",
        json_body={"target": target, "frame_id": "base_link", "link_name": "tcp", "check_collisions": False},
        timeout=20.0,
    )
    assert ik.status_code == 200, ik.text
    ik_data = ik.json()
    assert ik_data["success"] is True and ik_data["reachable"] is True
    assert len(ik_data["joints"]) == 7 and ik_data["collision_free"] is True

    reach = client.post(
        "/api/v1/kinematics/reachability",
        json_body={"joints": q0, "check_collisions": True, "singularity_threshold": 0.05},
        timeout=15.0,
    )
    assert reach.status_code == 200, reach.text
    assert reach.json()["valid"] is True and reach.json()["reachable"] is True
    reach_target = client.post(
        "/api/v1/kinematics/reachability",
        json_body={"target": target, "frame_id": "base_link", "check_collisions": False},
        timeout=20.0,
    )
    assert reach_target.status_code == 200, reach_target.text
    assert reach_target.json()["reachable"] is True and reach_target.json()["mode"] == "pose"

    jac = client.post("/api/v1/kinematics/jacobian", json_body={"joints": q0}, timeout=15.0)
    assert jac.status_code == 200, jac.text
    jac_data = jac.json()
    assert jac_data["rows"] == 6 and jac_data["cols"] == 7 and len(jac_data["matrix"]) == 42

    sing = client.post(
        "/api/v1/kinematics/singularity",
        json_body={"joints": q0, "singularity_threshold": 0.05},
        timeout=15.0,
    )
    assert sing.status_code == 200, sing.text
    assert sing.json()["success"] is True and sing.json()["singular"] is False
    singular_zero = client.post(
        "/api/v1/kinematics/singularity",
        json_body={"joints": [0.0] * 7, "singularity_threshold": 0.05},
        timeout=15.0,
    )
    assert singular_zero.status_code == 200 and singular_zero.json()["singular"] is True

    transform = client.post(
        "/api/v1/kinematics/transform",
        json_body={"from_frame": "world", "to_frame": "tcp", "joints": q0},
        timeout=15.0,
    )
    assert transform.status_code == 200, transform.text
    transform_data = transform.json()
    assert transform_data["success"] is True
    assert transform_data["parent_frame"] == "world" and transform_data["child_frame"] == "tcp"
    quaternion = transform_data["orientation"]["quaternion"]
    assert set(quaternion.keys()) == {"x", "y", "z", "w"}

    # kinematics: отрицательные сценарии.
    _assert_error(
        client.post(
            "/api/v1/kinematics/fk",
            json_body={"joints": q0, "link_name": "no_such_link", "frame_id": "base_link"},
            timeout=15.0,
        ),
        404,
    )
    far_target = {"x": 5.0, "y": 5.0, "z": 5.0, "a": 0.0, "b": 0.0, "c": 0.0}
    _assert_error(
        client.post(
            "/api/v1/kinematics/ik",
            json_body={"target": far_target, "frame_id": "base_link"},
            timeout=20.0,
        ),
        422,
        "IK_UNREACHABLE",
    )
    _assert_error(
        client.post(
            "/api/v1/kinematics/reachability",
            json_body={"target": far_target, "frame_id": "base_link"},
            timeout=20.0,
        ),
        422,
    )
    _assert_error(
        client.post("/api/v1/kinematics/jacobian", json_body={"joints": [0.0] * 6}, timeout=10.0),
        422,
        "VALIDATION_ERROR",
    )
    _assert_error(
        client.post("/api/v1/kinematics/singularity", json_body={"joints": [0.0] * 6}, timeout=10.0),
        422,
        "VALIDATION_ERROR",
    )
    _assert_error(
        client.post(
            "/api/v1/kinematics/transform",
            json_body={"from_frame": "world", "to_frame": "no_such_frame", "joints": q0},
            timeout=15.0,
        ),
        404,
    )


# ---------------------------------------------------------------------------
# 4. Каталог tools и positions
# ---------------------------------------------------------------------------


def test_04_catalog_tools_and_positions(stack_and_api, api_without_ros) -> None:
    """Группы tools и positions: успешный и отрицательный сценарий каждой операции."""
    _session, _api, client = stack_and_api
    no_ros, _server = api_without_ros

    tools = client.get("/api/v1/tools", timeout=15.0)
    assert tools.status_code == 200, tools.text
    tools_data = tools.json()
    tool_ids = {item["id"] for item in tools_data["tools"]}
    assert {"none", "patron"} <= tool_ids
    active_tool = client.get("/api/v1/tools/active", timeout=15.0)
    assert active_tool.status_code == 200, active_tool.text
    assert active_tool.json()["id"] == tools_data["active"]
    one_tool = client.get("/api/v1/tools/patron", timeout=15.0)
    assert one_tool.status_code == 200 and one_tool.json()["tcp_link"] == "tcp"
    tcp = client.get("/api/v1/tools/patron/tcp", timeout=15.0)
    assert tcp.status_code == 200, tcp.text
    assert tcp.json()["tool_id"] == "patron" and tcp.json()["tcp_link"] == "tcp"
    _assert_error(no_ros.get("/api/v1/tools", timeout=10.0), 503)
    _assert_error(no_ros.get("/api/v1/tools/active", timeout=10.0), 503)
    _assert_error(client.get("/api/v1/tools/no_such_tool", timeout=15.0), 404)
    _assert_error(client.get("/api/v1/tools/no_such_tool/tcp", timeout=15.0), 404)

    q0 = _robot_joints(client)
    listed = client.get("/api/v1/positions", timeout=15.0)
    assert listed.status_code == 200, listed.text
    names = {item["name"] for item in listed.json()["positions"]}
    assert {"home", "work"} <= names
    home = client.get("/api/v1/positions/home", timeout=15.0)
    assert home.status_code == 200 and home.json()["position"]["name"] == "home"
    _assert_error(no_ros.get("/api/v1/positions", timeout=10.0), 503)
    _assert_error(client.get("/api/v1/positions/no_such_pose", timeout=15.0), 404)

    user_pose = f"stage12_pose_{uuid.uuid4().hex[:6]}"
    created = client.post(
        "/api/v1/positions",
        json_body={"name": user_pose, "positions": q0, "group": "iiwa_arm", "description": "Тестовая позиция этапа 12"},
        timeout=15.0,
    )
    assert created.status_code == 200, created.text
    assert created.json()["position"]["name"] == user_pose
    duplicate = client.post(
        "/api/v1/positions",
        json_body={"name": user_pose, "positions": q0, "group": "iiwa_arm", "description": "Дубликат"},
        timeout=15.0,
    )
    _assert_error(duplicate, 409, "NAMED_POSE_EXISTS")
    updated = client.put(
        f"/api/v1/positions/{user_pose}",
        json_body={"positions": q0, "group": "iiwa_arm", "description": "Обновлённая позиция"},
        timeout=15.0,
    )
    assert updated.status_code == 200, updated.text
    assert updated.json()["position"]["description"] == "Обновлённая позиция"
    builtin_update = client.put(
        "/api/v1/positions/home",
        json_body={"positions": q0, "group": "iiwa_arm", "description": "Нельзя"},
        timeout=15.0,
    )
    _assert_error(builtin_update, 409, "NAMED_POSE_BUILTIN")
    deleted = client.delete(f"/api/v1/positions/{user_pose}", timeout=15.0)
    assert deleted.status_code == 200 and deleted.json()["deleted"] is True
    _assert_error(client.get(f"/api/v1/positions/{user_pose}", timeout=15.0), 404)
    builtin_delete = client.delete("/api/v1/positions/home", timeout=15.0)
    _assert_error(builtin_delete, 409, "NAMED_POSE_BUILTIN")
    _assert_error(
        client.post(
            "/api/v1/positions",
            json_body={"name": "bad_pose_len", "positions": q0[:6], "group": "iiwa_arm"},
            timeout=15.0,
        ),
        422,
        "VALIDATION_ERROR",
    )

    capture_name = f"stage12_capture_{uuid.uuid4().hex[:6]}"
    captured = client.post(
        "/api/v1/positions/capture",
        json_body={"name": capture_name, "group": "iiwa_arm", "description": "Захват этап 12"},
        timeout=20.0,
    )
    assert captured.status_code == 200, captured.text
    captured_data = captured.json()
    assert captured_data["position"]["builtin"] is False
    assert len(captured_data["position"]["positions"]) == 7
    assert max(abs(a - b) for a, b in zip(captured_data["position"]["positions"], q0)) < 0.05
    bad_capture = client.post(
        "/api/v1/positions/capture",
        json_body={"name": "home", "group": "iiwa_arm", "description": "Перезапись штатной"},
        timeout=15.0,
    )
    _assert_error(bad_capture, 409, "NAMED_POSE_BUILTIN")
    cleanup = client.delete(f"/api/v1/positions/{capture_name}", timeout=15.0)
    assert cleanup.status_code == 200, cleanup.text


# ---------------------------------------------------------------------------
# 5. Каталог trajectories
# ---------------------------------------------------------------------------


def test_05_catalog_trajectories(stack_and_api, api_without_ros) -> None:
    """Группа trajectories: импорт, версии, проверка, smooth/retime, экспорт, execute, удаление."""
    _session, _api, client = stack_and_api
    no_ros, _server = api_without_ros
    _ensure_idle_unlocked(client)
    q0 = _robot_joints(client)
    qb = list(q0)
    qb[0] = _clamp_joint_value(qb[0] + 0.06)
    qb[2] = _clamp_joint_value(qb[2] - 0.03)
    qc = list(qb)
    qc[0] = _clamp_joint_value(qc[0] + 0.04)
    qc[3] = _clamp_joint_value(qc[3] - 0.04)
    content = _trajectory_csv([(0.0, q0), (0.8, qb), (1.6, qc)])

    imported = client.post(
        "/api/v1/trajectories/import",
        json_body={"format": "csv", "content": content, "source": "test:stage12"},
        timeout=40.0,
    )
    assert imported.status_code == 200, imported.text
    imported_data = imported.json()
    assert imported_data["success"] is True and imported_data["trajectory_id"]
    trajectory_id = str(imported_data["trajectory_id"])
    assert imported_data["trajectory"]["waypoint_count"] == 3
    assert imported_data["trajectory"]["units"]["position"] == "рад"
    assert len(imported_data["trajectory"]["start_joints"]) == 7

    bad_import = client.post(
        "/api/v1/trajectories/import",
        json_body={"format": "csv", "content": "time_from_start,joint1\n0.0,nan\n", "source": "test:bad"},
        timeout=30.0,
    )
    _assert_error(bad_import, 422)
    _assert_error(
        client.post(
            "/api/v1/trajectories/import",
            json_body={"format": "xml", "content": "<bad/>", "source": "test:bad"},
            timeout=15.0,
        ),
        422,
        "VALIDATION_ERROR",
    )

    listed = client.get("/api/v1/trajectories", timeout=15.0)
    assert listed.status_code == 200, listed.text
    assert any(item["id"] == trajectory_id for item in listed.json()["trajectories"])
    _assert_error(no_ros.get("/api/v1/trajectories", timeout=10.0), 503)
    assert client.get("/api/v1/trajectories", timeout=10.0).json()["count"] >= 1

    got = client.get(f"/api/v1/trajectories/{trajectory_id}", timeout=15.0)
    assert got.status_code == 200, got.text
    assert got.json()["trajectory"]["id"] == trajectory_id
    assert len(got.json()["trajectory"]["waypoints"]) == 3
    _assert_error(client.get("/api/v1/trajectories/traj-no-such", timeout=15.0), 404)

    exported = client.get(
        f"/api/v1/trajectories/{trajectory_id}/export", params={"format": "json"}, timeout=15.0
    )
    assert exported.status_code == 200, exported.text
    assert exported.json()["format"] == "json" and "points" in exported.json()["content"]
    exported_csv = client.get(
        f"/api/v1/trajectories/{trajectory_id}/export", params={"format": "csv"}, timeout=15.0
    )
    assert exported_csv.status_code == 200 and "time_from_start" in exported_csv.json()["content"]
    _assert_error(client.get("/api/v1/trajectories/traj-no-such/export", timeout=15.0), 404)
    _assert_error(
        client.get(
            f"/api/v1/trajectories/{trajectory_id}/export", params={"format": "xml"}, timeout=15.0
        ),
        422,
    )

    validated = client.post(f"/api/v1/trajectories/{trajectory_id}/validate", timeout=35.0)
    assert validated.status_code == 200, validated.text
    assert validated.json()["valid"] is True and validated.json()["authorized"] is True
    _assert_error(client.post("/api/v1/trajectories/traj-no-such/validate", timeout=20.0), 404)

    smoothed = client.post(
        f"/api/v1/trajectories/{trajectory_id}/smooth",
        json_body={"velocity_scale": 0.5, "acceleration_scale": 0.5},
        timeout=45.0,
    )
    assert smoothed.status_code == 200, smoothed.text
    smooth_id = str(smoothed.json()["trajectory_id"])
    assert smooth_id != trajectory_id and smoothed.json()["trajectory"]["valid"] is True
    _assert_error(
        client.post(
            f"/api/v1/trajectories/{trajectory_id}/smooth",
            json_body={"velocity_scale": 1.5, "acceleration_scale": 0.5},
            timeout=15.0,
        ),
        422,
        "VALIDATION_ERROR",
    )

    retimed = client.post(
        f"/api/v1/trajectories/{trajectory_id}/retime",
        json_body={"velocity_scale": 0.5, "acceleration_scale": 0.5},
        timeout=45.0,
    )
    assert retimed.status_code == 200, retimed.text
    retime_id = str(retimed.json()["trajectory_id"])
    assert retime_id not in (trajectory_id, smooth_id)
    _assert_error(client.post("/api/v1/trajectories/traj-no-such/retime", timeout=20.0), 404)

    # Исполнение через POST trajectories/{id}/execute: проверка разрешения и постановка задачи.
    execute = client.post(
        f"/api/v1/trajectories/{retime_id}/execute",
        json_body={"mode": "plan_only", "source": "test:stage12"},
        timeout=45.0,
    )
    assert execute.status_code == 202, execute.text
    accepted = execute.json()
    assert accepted.get("task_id") and accepted.get("state") == "queued"
    task = _wait_task(client, str(accepted["task_id"]), timeout=60.0)
    assert task["state"] == "succeeded", task
    result = client.get(f"/api/v1/tasks/{accepted['task_id']}/result", timeout=15.0)
    assert result.status_code == 200, result.text
    assert result.json()["trajectory_id"] == retime_id
    assert result.json().get("plan_id")
    _assert_error(client.post("/api/v1/trajectories/traj-no-such/execute", json_body={}, timeout=20.0), 404)

    deleted = client.delete(f"/api/v1/trajectories/{retime_id}", timeout=15.0)
    assert deleted.status_code == 200, deleted.text
    assert deleted.json()["deleted"] is True
    _assert_error(client.get(f"/api/v1/trajectories/{retime_id}", timeout=15.0), 404)
    _assert_error(client.delete(f"/api/v1/trajectories/{retime_id}", timeout=15.0), 404)
    # Удаляем созданные тестом версии, кроме, возможно, используемых позже.
    for extra_id in (smooth_id, trajectory_id):
        cleanup = client.delete(f"/api/v1/trajectories/{extra_id}", timeout=15.0)
        assert cleanup.status_code == 200, cleanup.text


# ---------------------------------------------------------------------------
# 5b. Каталог cameras (REST)
# ---------------------------------------------------------------------------


def test_05b_catalog_cameras_rest(stack_and_api, api_without_ros) -> None:
    """Группа cameras: список, статус, кадры RGB/глубины/точек, CameraInfo, поза и управление."""
    _session, _api, client = stack_and_api
    no_ros, _server = api_without_ros

    cameras = client.get("/api/v1/cameras", timeout=15.0)
    assert cameras.status_code == 200, cameras.text
    cameras_data = cameras.json()
    assert cameras_data["success"] is True and cameras_data["count"] >= 2
    ids = {item["id"]: item for item in cameras_data["cameras"]}
    assert ids["d455_top"]["enabled"] is True and ids["d455_hand"]["enabled"] is True
    _assert_error(no_ros.get("/api/v1/cameras", timeout=10.0), 503)

    status = client.get("/api/v1/cameras/d455_top/status", timeout=15.0)
    assert status.status_code == 200, status.text
    status_data = status.json()
    assert status_data["enabled"] is True and status_data["points_enabled"] is True
    assert status_data["optical_frame"] == "d455_top_optical_frame"
    _assert_error(client.get("/api/v1/cameras/no_such_camera/status", timeout=15.0), 404, "CAMERA_NOT_FOUND")

    rgb = client.get("/api/v1/cameras/d455_top/rgb", timeout=20.0)
    assert rgb.status_code == 200, rgb.text
    rgb_data = rgb.json()
    assert rgb_data["encoding"] == "png" and rgb_data["mime"] == "image/png"
    assert (rgb_data["width"], rgb_data["height"]) == (640, 480)
    assert rgb_data["frame_id"] == "d455_top_optical_frame"
    assert base64.b64decode(rgb_data["data"]).startswith(b"\x89PNG\r\n\x1a\n")
    _assert_error(client.get("/api/v1/cameras/no_such_camera/rgb", timeout=15.0), 404, "CAMERA_NOT_FOUND")

    depth = client.get("/api/v1/cameras/d455_top/depth", timeout=20.0)
    assert depth.status_code == 200, depth.text
    depth_data = depth.json()
    assert depth_data["encoding"] == "float32le"
    assert depth_data["byte_order"] == "little-endian" and depth_data["units"] == "m"
    assert len(base64.b64decode(depth_data["data"])) == 640 * 480 * 4
    _assert_error(client.get("/api/v1/cameras/no_such_camera/depth", timeout=15.0), 404, "CAMERA_NOT_FOUND")

    points = client.get("/api/v1/cameras/d455_top/points", timeout=25.0)
    assert points.status_code == 200, points.text
    points_data = points.json()
    assert points_data["encoding"] == "xyz_float32le"
    assert points_data["byte_order"] == "little-endian" and points_data["units"] == "m"
    assert points_data["point_step"] == 12 and points_data["row_step"] == 640 * 12
    assert [field["name"] for field in points_data["fields"][:3]] == ["x", "y", "z"]
    _assert_error(client.get("/api/v1/cameras/no_such_camera/points", timeout=15.0), 404, "CAMERA_NOT_FOUND")

    info = client.get("/api/v1/cameras/d455_top/info", timeout=20.0)
    assert info.status_code == 200, info.text
    info_data = info.json()
    assert info_data["frame_id"] == "d455_top_optical_frame"
    assert len(info_data["k"]) == 9 and len(info_data["p"]) == 12
    _assert_error(client.get("/api/v1/cameras/no_such_camera/info", timeout=15.0), 404, "CAMERA_NOT_FOUND")

    pose = client.get("/api/v1/cameras/d455_top/pose", timeout=15.0)
    assert pose.status_code == 200, pose.text
    pose_data = pose.json()
    assert pose_data["parent_frame"] == "world"
    assert pose_data["child_frame"] == "d455_top_optical_frame"
    assert math.isfinite(float(pose_data["position"]["x"]))
    _assert_error(client.get("/api/v1/cameras/no_such_camera/pose", timeout=15.0), 404, "CAMERA_NOT_FOUND")

    # Управление камерой: disable/enable и явные ошибки потоков.
    disabled = client.post("/api/v1/cameras/d455_top/disable", timeout=15.0)
    assert disabled.status_code == 200 and disabled.json()["enabled"] is False
    _assert_error(client.get("/api/v1/cameras/d455_top/rgb", timeout=15.0), 409, "CAMERA_DISABLED")
    _assert_error(
        client.post("/api/v1/cameras/no_such_camera/disable", timeout=15.0),
        404,
        "CAMERA_NOT_FOUND",
    )
    enabled_no_points = client.post(
        "/api/v1/cameras/d455_top/enable",
        json_body={"points_enabled": False},
        timeout=20.0,
    )
    assert enabled_no_points.status_code == 200, enabled_no_points.text
    assert enabled_no_points.json()["enabled"] is True
    assert enabled_no_points.json()["points_enabled"] is False
    _assert_error(client.get("/api/v1/cameras/d455_top/points", timeout=15.0), 409, "STREAM_DISABLED")
    _assert_error(
        client.post("/api/v1/cameras/no_such_camera/enable", timeout=15.0),
        404,
        "CAMERA_NOT_FOUND",
    )
    enabled = client.post(
        "/api/v1/cameras/d455_top/enable",
        json_body={"points_enabled": True},
        timeout=20.0,
    )
    assert enabled.status_code == 200 and enabled.json()["points_enabled"] is True
    _wait_until(
        lambda: client.get("/api/v1/cameras/d455_top/rgb", timeout=20.0).status_code == 200,
        timeout=25.0,
        step=0.3,
        message="восстановление кадров камеры после enable",
    )


# ---------------------------------------------------------------------------
# 6. Каталог scene и simulation
# ---------------------------------------------------------------------------


def _scene_object_body(object_id: str, x: float, y: float, z: float, replace: bool = False) -> dict:
    """Тело объекта сцены с размерами и позой в SI."""
    return {
        "id": object_id,
        "shape": "box",
        "dimensions": {"x": 0.08, "y": 0.08, "z": 0.08},
        "pose": {"x": x, "y": y, "z": z, "a": 0.0, "b": 0.0, "c": 0.0},
        "is_static": True,
        "replace": replace,
    }


def test_06_catalog_scene_and_simulation(stack_and_api, api_without_ros) -> None:
    """Группы scene и simulation: успешный и отрицательный сценарий каждой операции (кроме reset)."""
    _session, _api, client = stack_and_api
    no_ros, _server = api_without_ros

    objects = client.get("/api/v1/scene/objects", timeout=15.0)
    assert objects.status_code == 200, objects.text
    assert objects.json()["success"] is True
    _assert_error(no_ros.get("/api/v1/scene/objects", timeout=10.0), 503)

    scene_id = f"stage12_scene_{uuid.uuid4().hex[:6]}"
    body = _scene_object_body(scene_id, 1.4, 1.0, 0.5)
    created = client.post("/api/v1/scene/objects", json_body=body, timeout=35.0)
    assert created.status_code == 200, created.text
    created_data = created.json()
    assert created_data["success"] is True and created_data["object"]["id"] == scene_id
    duplicate = client.post("/api/v1/scene/objects", json_body=body, timeout=30.0)
    _assert_error(duplicate, 409, "OBJECT_ALREADY_EXISTS")
    _assert_error(
        client.post(
            "/api/v1/scene/objects",
            json_body={**body, "id": f"{scene_id}_bad", "shape": "конус"},
            timeout=15.0,
        ),
        422,
        "VALIDATION_ERROR",
    )

    moved_body = {**_scene_object_body(scene_id, 1.5, 1.1, 0.5), "id": scene_id}
    updated = client.put(f"/api/v1/scene/objects/{scene_id}", json_body=moved_body, timeout=35.0)
    assert updated.status_code == 200, updated.text
    assert abs(float(updated.json()["object"]["pose"]["position"]["x"]) - 1.5) < 0.2
    patched = client.request(
        "PATCH",
        f"/api/v1/scene/objects/{scene_id}",
        json_body={"collision_enabled": False},
        timeout=35.0,
    )
    assert patched.status_code == 200, patched.text
    patched_obj = patched.json()["object"]
    assert patched_obj["collision_enabled"] is False
    assert abs(float(patched_obj["dimensions"]["x"]) - 0.08) < 1e-9
    assert abs(float(patched_obj["pose"]["position"]["x"]) - 1.5) < 0.2
    _assert_error(
        client.request(
            "PATCH",
            f"/api/v1/scene/objects/{scene_id}",
            json_body={"unknown_field": 1},
            timeout=15.0,
        ),
        422,
        "VALIDATION_ERROR",
    )
    _assert_error(
        client.request(
            "PATCH",
            f"/api/v1/scene/objects/{scene_id}",
            json_body={},
            timeout=15.0,
        ),
        422,
        "INVALID_OBJECT",
    )
    repatched = client.request(
        "PATCH",
        f"/api/v1/scene/objects/{scene_id}",
        json_body={"collision_enabled": True},
        timeout=35.0,
    )
    assert repatched.status_code == 200 and repatched.json()["object"]["collision_enabled"] is True
    _assert_error(
        client.put(
            f"/api/v1/scene/objects/no-such-scene-object",
            json_body=_scene_object_body("no-such-scene-object", 1.5, 1.1, 0.5),
            timeout=20.0,
        ),
        404,
        "OBJECT_NOT_FOUND",
    )

    attached = client.post(
        "/api/v1/scene/attach",
        json_body={
            "id": scene_id,
            "link_name": "tcp",
            "use_relative_pose": True,
            "relative_pose": {"x": 0.0, "y": 0.0, "z": 0.12, "a": 0.0, "b": 0.0, "c": 0.0},
        },
        timeout=35.0,
    )
    assert attached.status_code == 200, attached.text
    assert attached.json()["object"]["attached"] is True
    _assert_error(
        client.post("/api/v1/scene/attach", json_body={"id": "no-such-scene-object"}, timeout=20.0),
        404,
        "OBJECT_NOT_FOUND",
    )
    detached = client.post("/api/v1/scene/detach", json_body={"id": scene_id}, timeout=35.0)
    assert detached.status_code == 200, detached.text
    assert detached.json()["object"]["attached"] is False
    _assert_error(
        client.post("/api/v1/scene/detach", json_body={"id": "no-such-scene-object"}, timeout=20.0),
        404,
        "OBJECT_NOT_FOUND",
    )

    collision = client.post(
        "/api/v1/scene/collision",
        json_body={
            "poses": [{"x": 1.0, "y": 1.0, "z": 2.0, "a": 0.0, "b": 0.0, "c": 0.0}],
            "radius": 0.01,
            "expected_revision": 0,
            "expected_epoch": 0,
        },
        timeout=20.0,
    )
    assert collision.status_code == 200, collision.text
    assert collision.json()["success"] is True
    _assert_error(
        client.post(
            "/api/v1/scene/collision",
            json_body={"poses": [], "radius": 0.01},
            timeout=15.0,
        ),
        422,
        "VALIDATION_ERROR",
    )

    deleted = client.delete(f"/api/v1/scene/objects/{scene_id}", timeout=30.0)
    assert deleted.status_code == 200, deleted.text
    _assert_error(client.delete(f"/api/v1/scene/objects/{scene_id}", timeout=20.0), 404, "OBJECT_NOT_FOUND")

    # simulation: статус и объекты.
    status = client.get("/api/v1/simulation/status", timeout=15.0)
    assert status.status_code == 200, status.text
    status_data = status.json()
    assert status_data["success"] is True
    assert status_data["mode"] == "simulation" and status_data["in_simulation"] is True
    assert status_data["consistent"] is True and status_data["stale"] is False
    _assert_error(no_ros.get("/api/v1/simulation/status", timeout=10.0), 503)

    sim_objects = client.get("/api/v1/simulation/objects", timeout=15.0)
    assert sim_objects.status_code == 200, sim_objects.text
    assert "objects" in sim_objects.json()
    _assert_error(no_ros.get("/api/v1/simulation/objects", timeout=10.0), 503)

    # Время симуляции: пауза, шаг, продолжение, скорость.
    pause = client.post("/api/v1/simulation/pause", timeout=20.0)
    assert pause.status_code == 200, pause.text
    assert pause.json()["paused"] is True
    _assert_error(no_ros.post("/api/v1/simulation/pause", json_body={}, timeout=10.0), 503)
    step_bad = client.post("/api/v1/simulation/step", json_body={"steps": 2}, timeout=10.0)
    _assert_error(step_bad, 422, "VALIDATION_ERROR")
    step = client.post("/api/v1/simulation/step", json_body={"steps": 1}, timeout=20.0)
    assert step.status_code == 200, step.text
    assert step.json()["success"] is True
    resume = client.post("/api/v1/simulation/resume", timeout=20.0)
    assert resume.status_code == 200, resume.text
    assert resume.json()["paused"] is False
    _assert_error(no_ros.post("/api/v1/simulation/resume", json_body={}, timeout=10.0), 503)
    speed_bad = client.post("/api/v1/simulation/speed", json_body={"speed_factor": 0.0}, timeout=10.0)
    _assert_error(speed_bad, 422, "VALIDATION_ERROR")
    speed = client.post("/api/v1/simulation/speed", json_body={"speed_factor": 1.0}, timeout=20.0)
    assert speed.status_code == 200, speed.text
    assert abs(float(speed.json()["speed_factor"]) - 1.0) < 1e-6

    # Объекты simulation: создание, обновление, удаление.
    sim_id = f"stage12_sim_{uuid.uuid4().hex[:6]}"
    sim_body = _scene_object_body(sim_id, 1.6, 1.2, 0.5)
    sim_created = client.post("/api/v1/simulation/objects", json_body=sim_body, timeout=35.0)
    assert sim_created.status_code == 200, sim_created.text
    assert sim_created.json()["object"]["id"] == sim_id
    _assert_error(
        client.post("/api/v1/simulation/objects", json_body=sim_body, timeout=30.0),
        409,
        "OBJECT_ALREADY_EXISTS",
    )
    sim_updated = client.put(
        f"/api/v1/simulation/objects/{sim_id}",
        json_body=_scene_object_body(sim_id, 1.7, 1.2, 0.5),
        timeout=35.0,
    )
    assert sim_updated.status_code == 200, sim_updated.text
    assert abs(float(sim_updated.json()["object"]["pose"]["position"]["x"]) - 1.7) < 0.2
    _assert_error(
        client.put(
            "/api/v1/simulation/objects/no-such-sim-object",
            json_body=_scene_object_body("no-such-sim-object", 1.7, 1.2, 0.5),
            timeout=20.0,
        ),
        404,
        "OBJECT_NOT_FOUND",
    )
    sim_deleted = client.delete(f"/api/v1/simulation/objects/{sim_id}", timeout=30.0)
    assert sim_deleted.status_code == 200, sim_deleted.text
    _assert_error(
        client.delete(f"/api/v1/simulation/objects/{sim_id}", timeout=20.0),
        404,
        "OBJECT_NOT_FOUND",
    )


# ---------------------------------------------------------------------------
# 7. Каталог motion и benchmarks
# ---------------------------------------------------------------------------


def _motion_plan_and_wait(client: ApiClient, path: str, body: dict, timeout: float = 90.0) -> dict:
    """Отправляет POST motion/... и ждёт завершения задачи ROS-владельца."""
    response = client.post(path, json_body=body, timeout=20.0)
    assert response.status_code == 202, f"{path}: {response.text}"
    accepted = response.json()
    assert accepted.get("task_id") and accepted.get("state") == "queued", accepted
    task = _wait_task(client, str(accepted["task_id"]), timeout=timeout)
    assert task["raw_state"] != "", task
    return task


def test_07_catalog_motion_and_benchmarks(stack_and_api, api_without_ros) -> None:
    """Группы motion и benchmarks: успешный и отрицательный сценарий каждой операции."""
    _session, _api, client = stack_and_api
    no_ros, _server = api_without_ros
    _ensure_idle_unlocked(client)
    q0 = _ensure_ready_pose(client)
    q_mid = list(q0)
    q_mid[0] = _clamp_joint_value(q_mid[0] + 0.04)
    q_mid[2] = _clamp_joint_value(q_mid[2] - 0.03)
    q1 = list(q_mid)
    q1[0] = _clamp_joint_value(q1[0] + 0.05)

    common = {
        "pipeline": "pilz",
        "planner": "PTP",
        "velocity_scale": 0.2,
        "acceleration_scale": 0.1,
        "mode": "plan_only",
    }
    # joints: plan_only и результат с trajectory_id.
    task = _motion_plan_and_wait(
        client, "/api/v1/motion/joints", {**common, "joints": q_mid}, timeout=90.0
    )
    assert task["state"] == "succeeded", task
    result = client.get(f"/api/v1/tasks/{task['task_id']}/result", timeout=15.0)
    assert result.status_code == 200, result.text
    assert result.json().get("trajectory_id"), result.json()
    assert result.json().get("plan_id")
    _assert_error(
        client.post(
            "/api/v1/motion/joints",
            json_body={**common, "joints": [9.0] + q0[1:]},
            timeout=15.0,
        ),
        422,
        "LIMIT_VIOLATION",
    )

    # pose: пример контракта с frame_id base_link, pipeline pilz и planner LIN.
    current_pose = _robot_pose(client, "base_link")
    pose_target = dict(current_pose)
    pose_target["x"] = float(pose_target["x"]) + 0.01
    pose_body = {
        "target": pose_target,
        "frame_id": "base_link",
        "pipeline": "pilz",
        "planner": "LIN",
        "velocity_scale": 0.2,
        "acceleration_scale": 0.1,
        "mode": "plan_only",
    }
    pose_response = client.post("/api/v1/motion/pose", json_body=pose_body, timeout=20.0)
    assert pose_response.status_code == 202, pose_response.text
    pose_accepted = pose_response.json()
    assert pose_accepted.get("task_id") and pose_accepted.get("state") == "queued"
    pose_task = _wait_task(client, str(pose_accepted["task_id"]), timeout=90.0)
    if pose_task["state"] != "succeeded":
        pose_debug = client.get(f"/api/v1/tasks/{pose_accepted['task_id']}/result", timeout=15.0)
        raise AssertionError(f"Планирование pose не выполнено: {pose_task} result={pose_debug.text}")
    assert pose_task["state"] == "succeeded", pose_task
    pose_result = client.get(f"/api/v1/tasks/{pose_accepted['task_id']}/result", timeout=15.0)
    assert pose_result.status_code == 200 and pose_result.json().get("trajectory_id")
    # Отдельно проверяем точный пример тела из design.md: 202 и state queued.
    example_body = {
        "target": {"x": 0.4, "y": 0.2, "z": 0.5, "a": 0, "b": 1.57, "c": 0},
        "frame_id": "base_link",
        "pipeline": "pilz",
        "planner": "LIN",
        "velocity_scale": 0.2,
        "acceleration_scale": 0.1,
        "mode": "plan_only",
    }
    example_response = client.post("/api/v1/motion/pose", json_body=example_body, timeout=20.0)
    assert example_response.status_code == 202, example_response.text
    example_data = example_response.json()
    assert set(example_data.keys()) >= {"task_id", "state"}
    assert example_data["state"] == "queued"
    _wait_task(client, str(example_data["task_id"]), timeout=60.0)
    _assert_error(
        client.post(
            "/api/v1/motion/pose",
            json_body={**pose_body, "velocity_scale": 1.5},
            timeout=15.0,
        ),
        422,
        "VALIDATION_ERROR",
    )
    _assert_error(
        client.post(
            "/api/v1/motion/pose",
            json_body={k: v for k, v in pose_body.items() if k != "frame_id"},
            timeout=15.0,
        ),
        422,
        "VALIDATION_ERROR",
    )

    # relative.
    rel_task = _motion_plan_and_wait(
        client,
        "/api/v1/motion/relative",
        {
            **common,
            "pipeline": "ompl",
            "planner": "RRTConnect",
            "relative": {"x": 0.01, "y": 0.0, "z": 0.0, "a": 0.0, "b": 0.0, "c": 0.0},
            "frame_id": "tcp",
        },
        timeout=90.0,
    )
    assert rel_task["state"] == "succeeded", rel_task
    _assert_error(
        client.post(
            "/api/v1/motion/relative",
            json_body={
                **common,
                "pipeline": "ompl",
                "planner": "RRTConnect",
                "relative": {"x": 0.0, "y": 0.0, "z": 0.0, "a": 0.0, "b": 0.0, "c": 0.0},
            },
            timeout=15.0,
        ),
        422,
        "VALIDATION_ERROR",
    )

    # named.
    named_task = _motion_plan_and_wait(
        client,
        "/api/v1/motion/named",
        {**common, "pipeline": "ompl", "planner": "RRTConnect", "name": "work"},
        timeout=90.0,
    )
    assert named_task["state"] == "succeeded", named_task
    _assert_error(
        client.post(
            "/api/v1/motion/named",
            json_body={**common, "name": ""},
            timeout=15.0,
        ),
        422,
        "VALIDATION_ERROR",
    )

    # Вспомогательные FK-позы в world для cartesian/circular/sequence.
    def fk_pose_world(joints: list[float]) -> dict:
        resp = client.post(
            "/api/v1/kinematics/fk",
            json_body={"joints": joints, "link_name": "tcp", "frame_id": "world"},
            timeout=15.0,
        )
        assert resp.status_code == 200, resp.text
        data = resp.json()
        euler = data["orientation"]["euler_rad"]
        return {
            "x": float(data["position"]["x"]),
            "y": float(data["position"]["y"]),
            "z": float(data["position"]["z"]),
            "a": float(euler["a"]),
            "b": float(euler["b"]),
            "c": float(euler["c"]),
        }

    p_mid = fk_pose_world(q_mid)
    p1 = fk_pose_world(q1)

    # cartesian.
    cart_task = _motion_plan_and_wait(
        client,
        "/api/v1/motion/cartesian",
        {
            **common,
            "pipeline": "ompl",
            "planner": "RRTConnect",
            "poses": [p_mid, p1],
            "frame_id": "world",
        },
        timeout=120.0,
    )
    assert cart_task["state"] == "succeeded", cart_task
    _assert_error(
        client.post(
            "/api/v1/motion/cartesian",
            json_body={
                **common,
                "pipeline": "ompl",
                "planner": "RRTConnect",
                "poses": [],
                "frame_id": "world",
            },
            timeout=15.0,
        ),
        422,
        "VALIDATION_ERROR",
    )

    # circular: дуга через промежуточную точку p_mid к p1.
    circ_task = _motion_plan_and_wait(
        client,
        "/api/v1/motion/circular",
        {
            **common,
            "pipeline": "pilz",
            "planner": "CIRC",
            "target": p1,
            "intermediate": p_mid,
            "frame_id": "world",
        },
        timeout=120.0,
    )
    assert circ_task["state"] == "succeeded", circ_task
    _assert_error(
        client.post(
            "/api/v1/motion/circular",
            json_body={
                **common,
                "pipeline": "pilz",
                "planner": "CIRC",
                "target": p1,
                "frame_id": "world",
            },
            timeout=15.0,
        ),
        422,
        "VALIDATION_ERROR",
    )

    # sequence: два линейных сегмента через p_mid и p1.
    seq_task = _motion_plan_and_wait(
        client,
        "/api/v1/motion/sequence",
        {
            **common,
            "pipeline": "pilz",
            "planner": "SEQUENCE",
            "frame_id": "world",
            "segments": [
                {"motion": "lin", "goal_type": "pose", "pose": p_mid, "blend_radius": 0.0},
                {"motion": "lin", "goal_type": "pose", "pose": p1, "blend_radius": 0.0},
            ],
        },
        timeout=120.0,
    )
    assert seq_task["state"] == "succeeded", seq_task
    _assert_error(
        client.post(
            "/api/v1/motion/sequence",
            json_body={
                **common,
                "pipeline": "ompl",
                "planner": "RRTConnect",
                "frame_id": "world",
                "segments": [
                    {"motion": "lin", "goal_type": "pose", "pose": p_mid, "blend_radius": 0.0}
                ],
            },
            timeout=20.0,
        ),
        422,
        "PLANNER_GOAL_UNSUPPORTED",
    )

    # parallel: явно выбранные два планировщика.
    par_response = client.post(
        "/api/v1/motion/parallel",
        json_body={
            "planners": ["ompl/RRTConnect", "pilz_industrial_motion_planner/PTP"],
            "goal_type": "joints",
            "joints": q_mid,
            "velocity_scale": 0.2,
            "acceleration_scale": 0.1,
            "timeout": 5.0,
        },
        timeout=20.0,
    )
    assert par_response.status_code == 202, par_response.text
    par_accepted = par_response.json()
    par_task = _wait_task(client, str(par_accepted["task_id"]), timeout=120.0)
    assert par_task["state"] == "succeeded", par_task
    par_result = client.get(f"/api/v1/tasks/{par_accepted['task_id']}/result", timeout=15.0)
    assert par_result.status_code == 200, par_result.text
    candidates = par_result.json().get("candidates", [])
    assert len(candidates) == 2 and all(item["planner"] in {"ompl/RRTConnect", "pilz_industrial_motion_planner/PTP"} for item in candidates), candidates
    assert any(item.get("trajectory_id") for item in candidates if item.get("success"))
    _assert_error(
        client.post(
            "/api/v1/motion/parallel",
            json_body={
                "planners": ["ompl/RRTConnect", "ompl/RRTConnect"],
                "goal_type": "joints",
                "joints": q_mid,
            },
            timeout=15.0,
        ),
        422,
        "VALIDATION_ERROR",
    )
    _assert_error(
        client.post(
            "/api/v1/motion/parallel",
            json_body={"planners": ["ompl/NoSuchPlanner"], "goal_type": "joints", "joints": q_mid},
            timeout=15.0,
        ),
        422,
        "PLANNER_NOT_FOUND",
    )

    # stop, stop-and-lock, reset; stop/status и status.
    status = client.get("/api/v1/motion/status", timeout=15.0)
    assert status.status_code == 200 and "locked" in status.json()
    _assert_error(no_ros.get("/api/v1/motion/status", timeout=10.0), 503)
    stop_status = client.get("/api/v1/motion/stop/status", timeout=15.0)
    assert stop_status.status_code == 200 and "stop_phase" in stop_status.json()
    _assert_error(no_ros.get("/api/v1/motion/stop/status", timeout=10.0), 503)

    stop = client.post("/api/v1/motion/stop", json_body={"reason": "Проверка stop"}, timeout=45.0)
    assert stop.status_code == 200, stop.text
    assert stop.json()["success"] is True
    assert stop.json()["state"] in ("IDLE", "READY")
    assert stop.json()["stop_confirmed"] is True
    _assert_error(no_ros.post("/api/v1/motion/stop", json_body={}, timeout=10.0), 503)

    latch = client.post(
        "/api/v1/motion/stop-and-lock",
        json_body={"reason": "Проверка stop-and-lock"},
        timeout=45.0,
    )
    assert latch.status_code == 200, latch.text
    latch_data = latch.json()
    assert latch_data["success"] is True and latch_data["state"] == "LOCKED"
    assert latch_data["locked"] is True and latch_data["stop_confirmed"] is True
    _assert_error(no_ros.post("/api/v1/motion/stop-and-lock", json_body={}, timeout=10.0), 503)
    # Повторный stop в LOCKED не снимает защёлку.
    repeat_stop = client.post("/api/v1/motion/stop", json_body={"reason": "Повторный stop"}, timeout=30.0)
    assert repeat_stop.status_code == 200 and repeat_stop.json()["locked"] is True
    world_epoch_before_motion_reset = int(
        client.get("/api/v1/simulation/status", timeout=15.0).json()["epoch"]
    )
    reset = client.post("/api/v1/motion/reset", json_body={"reason": "Снятие блокировки"}, timeout=60.0)
    assert reset.status_code == 200, reset.text
    reset_data = reset.json()
    assert reset_data["success"] is True and reset_data["state"] == "IDLE"
    assert reset_data["locked"] is False and reset_data["simulation_reset_performed"] is False
    assert reset_data["epoch_before"] == reset_data["epoch_after"]
    assert int(
        client.get("/api/v1/simulation/status", timeout=15.0).json()["epoch"]
    ) == world_epoch_before_motion_reset, "Сброс движения не должен сбрасывать мир Gazebo"
    _assert_error(no_ros.post("/api/v1/motion/reset", json_body={}, timeout=10.0), 503)

    # benchmarks: запуск серии, ожидание задачи, список, чтение, экспорт.
    benchmark_planners = ["ompl/RRTConnect"]
    bench_response = client.post(
        "/api/v1/benchmarks/run",
        json_body={
            "planners": benchmark_planners,
            "goal_type": "joints",
            "joints": q_mid,
            "repeats": 1,
            "timeout": 5.0,
        },
        timeout=20.0,
    )
    assert bench_response.status_code == 202, bench_response.text
    bench_accepted = bench_response.json()
    assert bench_accepted.get("task_id") and bench_accepted.get("state") == "queued"
    bench_task = _wait_task(client, str(bench_accepted["task_id"]), timeout=150.0)
    assert bench_task["state"] == "succeeded", bench_task
    bench_result = client.get(f"/api/v1/tasks/{bench_accepted['task_id']}/result", timeout=15.0)
    assert bench_result.status_code == 200, bench_result.text
    series_id = bench_result.json().get("series_id")
    assert series_id, bench_result.json()
    assert "summary" in bench_result.json() or "total_runs" in bench_result.json()
    _assert_error(
        client.post(
            "/api/v1/benchmarks/run",
            json_body={
                "planners": ["ompl/RRTConnect", "ompl/RRTConnect"],
                "goal_type": "joints",
                "joints": q_mid,
            },
            timeout=15.0,
        ),
        422,
        "VALIDATION_ERROR",
    )
    _assert_error(
        client.post(
            "/api/v1/benchmarks/run",
            json_body={"planners": ["ompl/RRTConnect"], "goal_type": "joints"},
            timeout=15.0,
        ),
        422,
        "VALIDATION_ERROR",
    )

    bench_list = client.get("/api/v1/benchmarks", timeout=15.0)
    assert bench_list.status_code == 200, bench_list.text
    assert series_id in bench_list.json()["series_ids"]
    _assert_error(no_ros.get("/api/v1/benchmarks", timeout=10.0), 503)

    bench_get = client.get(f"/api/v1/benchmarks/{series_id}", timeout=20.0)
    assert bench_get.status_code == 200, bench_get.text
    series_data = bench_get.json()["series"]
    assert series_data["series_id"] == series_id and series_data["total_runs"] >= 1
    assert len(series_data["runs"]) == series_data["total_runs"]
    _assert_error(client.get("/api/v1/benchmarks/benchmark-no-such", timeout=15.0), 404)

    bench_export = client.get(
        f"/api/v1/benchmarks/{series_id}/export", params={"format": "json"}, timeout=20.0
    )
    assert bench_export.status_code == 200, bench_export.text
    assert bench_export.json()["format"] == "json"
    parsed_export = json.loads(bench_export.json()["content"])
    assert parsed_export["series_id"] == series_id
    bench_csv = client.get(
        f"/api/v1/benchmarks/{series_id}/export", params={"format": "csv"}, timeout=20.0
    )
    assert bench_csv.status_code == 200 and "series_id" in bench_csv.json()["content"]
    _assert_error(client.get("/api/v1/benchmarks/benchmark-no-such/export", timeout=15.0), 404)
    _assert_error(
        client.get(f"/api/v1/benchmarks/{series_id}/export", params={"format": "xml"}, timeout=15.0),
        422,
    )


# ---------------------------------------------------------------------------
# Вспомогательные движения для подготовки несингулярной конфигурации
# ---------------------------------------------------------------------------

READY_JOINTS = [0.25, -0.35, 0.2, -0.6, 0.2, 0.5, 0.1]


def _wait_joints_stable(client: ApiClient, timeout: float = 25.0) -> list[float]:
    """Ждёт успокоения суставов по /joint_states, доступному через API."""
    deadline = time.monotonic() + timeout
    stable_since: Optional[float] = None
    previous: Optional[list[float]] = None
    last = _robot_joints(client)
    while time.monotonic() < deadline:
        try:
            resp = client.get("/api/v1/robot/state", timeout=10.0)
            if resp.status_code == 200:
                state = resp.json()["joints"]
                positions = [float(v) for v in state["position"]]
                velocities = [float(v) for v in state.get("velocity", [])]
                last = positions
                max_v = max((abs(v) for v in velocities), default=0.0)
                drift = 0.0 if previous is None else max(abs(a - b) for a, b in zip(previous, positions))
                if max_v <= 0.05 and drift <= 0.005:
                    if stable_since is None:
                        stable_since = time.monotonic()
                    elif time.monotonic() - stable_since >= 0.5:
                        return positions
                else:
                    stable_since = None
                previous = positions
        except Exception:
            pass
        time.sleep(0.1)
    return last


def _ensure_ready_pose(client: ApiClient) -> list[float]:
    """Переводит робота в несингулярную конфигурацию реальной траекторией Motion Manager."""
    current = _robot_joints(client)
    if max(abs(a - b) for a, b in zip(current, READY_JOINTS)) < 0.08:
        return current
    _ensure_idle_unlocked(client)
    current = _robot_joints(client)
    points = []
    for index, fraction in enumerate((0.0, 0.35, 0.7, 1.0)):
        target = [
            float(current[j] + (READY_JOINTS[j] - current[j]) * fraction)
            for j in range(7)
        ]
        points.append((1.5 * index, target))
    content = _trajectory_csv(points)
    trajectory_id = _import_csv(client, content, source="test:ready_pose")
    try:
        response = client.post(
            f"/api/v1/trajectories/{trajectory_id}/execute",
            json_body={"mode": "plan_and_execute", "source": "test:ready_pose"},
            timeout=45.0,
        )
        assert response.status_code == 202, response.text
        accepted = response.json()
        task = _wait_task(client, str(accepted["task_id"]), timeout=120.0)
        assert task["state"] == "succeeded", f"Подготовительное движение не выполнено: {task}"
        # succeeded задачи plan_and_execute допустим только после выхода
        # Motion Manager из PLANNING/EXECUTING в IDLE/READY.
        status = _motion_status(client)
        assert status["state"] in ("IDLE", "READY"), (
            "Задача подготовки помечена succeeded до завершения движения: "
            f"state={status['state']}, task={task}"
        )
    finally:
        client.delete(f"/api/v1/trajectories/{trajectory_id}", timeout=15.0)
    return _wait_joints_stable(client, timeout=25.0)


# ---------------------------------------------------------------------------
# 7b. Каталог servo (REST)
# ---------------------------------------------------------------------------


def test_07b_catalog_servo_rest(stack_and_api, api_without_ros) -> None:
    """Группа servo: start, stop, joints, twist, pose, status — успех и отказ."""
    _session, _api, client = stack_and_api
    no_ros, _server = api_without_ros
    _ensure_idle_unlocked(client)

    status = client.get("/api/v1/servo/status", timeout=15.0)
    assert status.status_code == 200 and status.json()["state"] in ("IDLE", "READY")
    _assert_error(no_ros.get("/api/v1/servo/status", timeout=10.0), 503)

    stream_id = f"stage12-rest-{uuid.uuid4().hex[:6]}"
    started = client.post(
        "/api/v1/servo/start",
        json_body={"stream_id": stream_id, "timeout": 1.2, "source": "test:stage12"},
        timeout=15.0,
    )
    assert started.status_code == 200, started.text
    assert started.json()["stream_id"] == stream_id
    _assert_error(
        client.post(
            "/api/v1/servo/start",
            json_body={"stream_id": "bad-timeout", "timeout": 3.0},
            timeout=10.0,
        ),
        422,
        "VALIDATION_ERROR",
    )

    joints = client.post(
        "/api/v1/servo/joints",
        json_body={
            "stream_id": stream_id,
            "sequence": 1,
            "ttl": 0.8,
            "joint_names": ["joint1"],
            "velocities": [0.3],
        },
        timeout=15.0,
    )
    assert joints.status_code == 200, joints.text
    assert joints.json()["state"] == "SERVO"
    dup_joints = client.post(
        "/api/v1/servo/joints",
        json_body={
            "stream_id": stream_id,
            "sequence": 1,
            "ttl": 0.8,
            "joint_names": ["joint1"],
            "velocities": [0.3],
        },
        timeout=15.0,
    )
    _assert_error(dup_joints, 409, "SERVO_STALE_SEQUENCE")

    twist = client.post(
        "/api/v1/servo/twist",
        json_body={
            "stream_id": stream_id,
            "sequence": 2,
            "ttl": 0.8,
            "linear": {"x": 0.01, "y": 0.0, "z": 0.0},
            "angular": {"x": 0.0, "y": 0.0, "z": 0.0},
            "frame_id": "base_link",
        },
        timeout=15.0,
    )
    assert twist.status_code == 200, twist.text
    dup_twist = client.post(
        "/api/v1/servo/twist",
        json_body={
            "stream_id": stream_id,
            "sequence": 2,
            "ttl": 0.8,
            "linear": {"x": 0.01, "y": 0.0, "z": 0.0},
            "angular": {"x": 0.0, "y": 0.0, "z": 0.0},
            "frame_id": "base_link",
        },
        timeout=15.0,
    )
    _assert_error(dup_twist, 409, "SERVO_STALE_SEQUENCE")

    pose_target = _robot_pose(client, "base_link")
    pose = client.post(
        "/api/v1/servo/pose",
        json_body={
            "stream_id": stream_id,
            "sequence": 3,
            "ttl": 0.8,
            "target": pose_target,
            "frame_id": "base_link",
        },
        timeout=15.0,
    )
    assert pose.status_code == 200, pose.text
    dup_pose = client.post(
        "/api/v1/servo/pose",
        json_body={
            "stream_id": stream_id,
            "sequence": 3,
            "ttl": 0.8,
            "target": pose_target,
            "frame_id": "base_link",
        },
        timeout=15.0,
    )
    _assert_error(dup_pose, 409, "SERVO_STALE_SEQUENCE")
    _wait_until(
        lambda: int(_motion_status(client).get("servo_sequence", 0)) >= 3,
        timeout=5.0,
        step=0.05,
        message="принятие sequence 3 Motion Manager",
    )

    stopped = client.post(
        "/api/v1/servo/stop",
        json_body={"reason": "Завершение REST-проверки Servo"},
        timeout=45.0,
    )
    assert stopped.status_code == 200, stopped.text
    assert stopped.json()["success"] is True and stopped.json()["stop_confirmed"] is True
    _assert_error(no_ros.post("/api/v1/servo/stop", json_body={}, timeout=10.0), 503)
    _ensure_idle_unlocked(client)


# ---------------------------------------------------------------------------
# 8. Режим оборудования real отклоняет операции симуляции
# ---------------------------------------------------------------------------


def test_08_equipment_mode_rejects_simulation_operations(
    installed_workspace: InstalledWorkspace, tmp_path_factory: pytest.TempPathFactory
) -> None:
    """Реальный режим узла симуляции отклоняет операции симуляции с 409 и русской причиной."""
    ws = installed_workspace
    tmp = tmp_path_factory.mktemp("robot_api_equipment_real")
    env, _domain, _drive, partition = _session_env(ws, "stage12_real")
    # Отдельный домен вне диапазонов живых модульных сессий (140–189, 231/232).
    env["ROS_DOMAIN_ID"] = "230"
    command = (
        "set -e\n"
        "source /opt/ros/jazzy/setup.bash\n"
        f"source '{ws.install}/setup.bash'\n"
        "exec ros2 run iiwa_simulation iiwa_simulation --ros-args "
        "-p mode:=real -p world_name:=workspace -p use_sim_time:=false"
    )
    log_path = tmp / "real_node.log"
    log_handle = open(log_path, "w", encoding="utf-8")
    node_proc = subprocess.Popen(
        ["bash", "--noprofile", "--norc", "-c", command],
        cwd=ws.workdir,
        env=env,
        stdout=log_handle,
        stderr=subprocess.STDOUT,
        start_new_session=True,
        text=True,
    )
    api = ApiServer(ws, env, tmp / "api_real.log", wait_timeout=0.5)
    try:
        api.start()
        client = ApiClient(api.base_url)

        def ready_status():
            response = client.get("/api/v1/simulation/status", timeout=5.0)
            if response.status_code != 200:
                return None
            data = response.json()
            if data.get("success") and data.get("mode") == "real":
                return data
            return None

        _wait_until(ready_status, timeout=30.0, step=0.25, message="узел симуляции в режиме real")
        mode = client.get("/api/v1/system/mode", timeout=10.0)
        assert mode.status_code == 200, mode.text
        assert mode.json()["mode"] == "real" and mode.json()["in_simulation"] is False
        status = client.get("/api/v1/simulation/status", timeout=10.0)
        assert status.status_code == 200 and status.json()["mode"] == "real"

        pause = client.post("/api/v1/simulation/pause", timeout=15.0)
        _assert_error(pause, 409, "SIMULATION_DISABLED")
        objects = client.post(
            "/api/v1/simulation/objects",
            json_body=_scene_object_body("real_mode_box", 1.0, 1.0, 1.0),
            timeout=15.0,
        )
        _assert_error(objects, 409, "SIMULATION_DISABLED")
        # Объекты сцены в режиме real обслуживает iiwa_scene; без него
        # устаревший /simulation/objects всё равно отклоняется, а не пишет в мир.
        legacy_objects = client.get("/api/v1/simulation/objects", timeout=15.0)
        _assert_error(legacy_objects, 409, "SIMULATION_DISABLED")
    finally:
        try:
            api.stop()
        finally:
            _terminate_process_group(node_proc, log_handle, timeout=5.0)
            remaining = _wait_no_marker_pids(partition)
            assert not remaining, f"Остались процессы real-сессии: {remaining}"


# ---------------------------------------------------------------------------
# 9. Приоритет: LOCKED, телеметрия, реконнект и перезапуск API
# ---------------------------------------------------------------------------


def test_09_priority_locked_telemetry_reconnect_and_api_restart(stack_and_api) -> None:
    """«Приоритет»: в LOCKED исполнение → 409 MOTION_LOCKED, телеметрия доступна, защёлка сохраняется."""
    session, api, client = stack_and_api
    _ensure_idle_unlocked(client)
    q0 = _robot_joints(client)
    qb = list(q0)
    qb[0] = _clamp_joint_value(qb[0] + 0.04)
    csv_content = _trajectory_csv([(0.0, q0), (0.8, qb)])
    trajectory_id = _import_csv(client, csv_content, source="test:priority")

    sim_before = client.get("/api/v1/simulation/status", timeout=15.0).json()
    latch = client.post(
        "/api/v1/motion/stop-and-lock",
        json_body={"reason": "Проверка приоритета LOCKED"},
        timeout=45.0,
    )
    assert latch.status_code == 200, latch.text
    assert latch.json()["locked"] is True and latch.json()["state"] == "LOCKED"

    try:
        # Чтение телеметрии в LOCKED доступно.
        status = _motion_status(client)
        assert status["state"] == "LOCKED" and status["locked"] is True
        assert client.get("/api/v1/robot/state", timeout=15.0).status_code == 200
        assert client.get("/api/v1/motion/stop/status", timeout=15.0).status_code == 200
        assert client.get("/api/v1/system/status", timeout=15.0).status_code == 200
        assert client.get("/api/v1/robot/pose", timeout=15.0).status_code == 200

        def telemetry_frame():
            with ws_connect(
                f"{api.ws_url}/api/v1/ws/telemetry",
                max_size=None,
                proxy=None,
                open_timeout=5.0,
            ) as ws:
                deadline = time.monotonic() + 8.0
                while time.monotonic() < deadline:
                    message = ws.recv(timeout=6.0)
                    frame = json.loads(message)
                    if frame.get("type") == "telemetry" and frame.get("motion", {}).get("locked") is True:
                        return frame
                raise AssertionError("Не получен кадр телеметрии с признаком блокировки")

        frame = telemetry_frame()
        assert frame["type"] == "telemetry"
        assert frame["motion"].get("locked") is True
        assert frame["motion"].get("state") == "LOCKED"

        # Исполнение motion, trajectory execute и servo получает 409 MOTION_LOCKED.
        current_pose = _robot_pose(client, "base_link")
        pose_body = {
            "target": current_pose,
            "frame_id": "base_link",
            "pipeline": "pilz",
            "planner": "LIN",
            "velocity_scale": 0.2,
            "acceleration_scale": 0.1,
            "mode": "plan_and_execute",
        }
        locked_motion = client.post("/api/v1/motion/pose", json_body=pose_body, timeout=20.0)
        _assert_error(locked_motion, 409, "MOTION_LOCKED")
        locked_trajectory = client.post(
            f"/api/v1/trajectories/{trajectory_id}/execute",
            json_body={"mode": "plan_and_execute"},
            timeout=25.0,
        )
        _assert_error(locked_trajectory, 409, "MOTION_LOCKED")
        locked_servo_start = client.post(
            "/api/v1/servo/start",
            json_body={"stream_id": "locked-servo", "timeout": 1.0},
            timeout=15.0,
        )
        _assert_error(locked_servo_start, 409, "MOTION_LOCKED")
        locked_servo_cmd = client.post(
            "/api/v1/servo/joints",
            json_body={
                "stream_id": "locked-servo",
                "sequence": 1,
                "ttl": 0.5,
                "joint_names": ["joint1"],
                "velocities": [0.2],
            },
            timeout=15.0,
        )
        _assert_error(locked_servo_cmd, 409, "MOTION_LOCKED")

        # stop/stop-and-lock принимаются без task_id и не снимают защёлку; planning в очереди не блокирует stop.
        plan_locked = client.post(
            "/api/v1/motion/joints",
            json_body={
                "joints": qb,
                "pipeline": "pilz",
                "planner": "PTP",
                "velocity_scale": 0.2,
                "acceleration_scale": 0.1,
                "mode": "plan_only",
            },
            timeout=20.0,
        )
        assert plan_locked.status_code == 202, plan_locked.text
        plan_task_id = plan_locked.json()["task_id"]
        stop_no_id = client.post("/api/v1/motion/stop", timeout=20.0)
        assert stop_no_id.status_code == 200, stop_no_id.text
        assert stop_no_id.json()["locked"] is True
        stop_lock_again = client.post("/api/v1/motion/stop-and-lock", timeout=30.0)
        assert stop_lock_again.status_code == 200 and stop_lock_again.json()["locked"] is True
        # Задача plan_only в LOCKED завершается без движения и не снимает защёлку.
        locked_plan_task = _wait_task(client, str(plan_task_id), timeout=90.0)
        assert locked_plan_task["state"] == "succeeded", locked_plan_task
        assert locked_plan_task["locked"] is True
        assert _motion_status(client)["state"] == "LOCKED"

        # Новый клиент (реконнект) видит ту же защёлку и телеметрию.
        other_client = ApiClient(api.base_url)
        assert _motion_status(other_client)["locked"] is True
        frame2 = telemetry_frame()
        assert frame2["motion"].get("locked") is True

        # Перезапуск API не снимает защёлку: её держит ROS-владелец Motion Manager.
        api.restart()
        restarted = ApiClient(api.base_url)
        _wait_until(
            lambda: restarted.get("/api/v1/system/health", timeout=5.0).status_code == 200,
            timeout=25.0,
            step=0.25,
            message="готовность API после перезапуска",
        )
        status_after_restart = _motion_status(restarted)
        assert status_after_restart["state"] == "LOCKED" and status_after_restart["locked"] is True
        locked_after_restart = restarted.post(
            "/api/v1/motion/pose", json_body=pose_body, timeout=20.0
        )
        _assert_error(locked_after_restart, 409, "MOTION_LOCKED")
        locked_servo_after_restart = restarted.post(
            "/api/v1/servo/start",
            json_body={"stream_id": "locked-after-restart", "timeout": 1.0},
            timeout=15.0,
        )
        _assert_error(locked_servo_after_restart, 409, "MOTION_LOCKED")
        frame3 = telemetry_frame()
        assert frame3["motion"].get("locked") is True

        # Мир при сбросе движения не сбрасывается, эпоха мира сохраняется.
        reset = restarted.post(
            "/api/v1/motion/reset",
            json_body={"reason": "Снятие защёлки после проверки"},
            timeout=60.0,
        )
        assert reset.status_code == 200, reset.text
        assert reset.json()["state"] == "IDLE" and reset.json()["locked"] is False
        sim_after = restarted.get("/api/v1/simulation/status", timeout=15.0).json()
        assert int(sim_after["epoch"]) == int(sim_before["epoch"])
    finally:
        client.delete(f"/api/v1/trajectories/{trajectory_id}", timeout=15.0)


# ---------------------------------------------------------------------------
# 10. Потоки: WebSocket телеметрии, камер и Servo
# ---------------------------------------------------------------------------


def _decode_frame_base64(frame: dict) -> bytes:
    """Декодирует data кадра WebSocket камеры."""
    return base64.b64decode(frame["data"])


def test_10_streams_ws_cameras_and_servo(stack_and_api) -> None:
    """«Потоки»: медленный клиент, форматы кадров камер, Servo sequence/ttl и потеря связи."""
    session, api, client = stack_and_api
    _ensure_idle_unlocked(client)

    # 1. Медленный клиент потока глубины не читает; быстрые клиенты телеметрии получают свежие кадры.
    fast_stop = threading.Event()
    fast_frames: dict[str, list[dict]] = {"fast1": [], "fast2": []}
    fast_errors: list[str] = []

    def reader(name: str) -> None:
        url = f"{api.ws_url}/api/v1/ws/telemetry"
        try:
            with ws_connect(
                url, max_size=None, max_queue=16, proxy=None, open_timeout=5.0
            ) as ws:
                # Не ограничиваем число принимаемых кадров: иначе при быстром
                # CI читатель останавливается на лимите раньше проверки
                # продолжения потока после закрытия медленного клиента.
                while not fast_stop.is_set():
                    try:
                        raw = ws.recv(timeout=1.0)
                    except TimeoutError:
                        continue
                    if isinstance(raw, bytes):
                        raw = raw.decode("utf-8")
                    fast_frames[name].append(json.loads(raw))
        except Exception as exc:  # noqa: BLE001
            fast_errors.append(f"{name}: {exc}")

    threads = [
        threading.Thread(target=reader, args=("fast1",), daemon=True),
        threading.Thread(target=reader, args=("fast2",), daemon=True),
    ]
    for thread in threads:
        thread.start()
    try:
        _wait_until(
            lambda: len(fast_frames["fast1"]) >= 1 and len(fast_frames["fast2"]) >= 1,
            timeout=15.0,
            step=0.1,
            message="первые кадры быстрых телеметрических клиентов",
        )
        slow_ws = ws_connect(
            f"{api.ws_url}/api/v1/ws/cameras/d455_top/depth",
            max_size=None,
            max_queue=1,
            proxy=None,
            open_timeout=5.0,
        )
        try:
            first_slow = json.loads(slow_ws.recv(timeout=15.0))
            assert first_slow["type"] == "frame" and first_slow["stream"] == "depth"
            counts_at_slow = (len(fast_frames["fast1"]), len(fast_frames["fast2"]))
            time.sleep(4.0)
            counts_during = (len(fast_frames["fast1"]), len(fast_frames["fast2"]))
            assert counts_during[0] > counts_at_slow[0], (
                "Медленный клиент заблокировал поток телеметрии fast1"
            )
            assert counts_during[1] > counts_at_slow[1], (
                "Медленный клиент заблокировал поток телеметрии fast2"
            )
            # Дочитываем медленный клиент до явного закрытия сервером по таймауту отправки.
            slow_error = None
            close_code = None
            close_reason = ""
            slow_closed = False
            drain_deadline = time.monotonic() + 15.0
            try:
                while time.monotonic() < drain_deadline:
                    raw = slow_ws.recv(timeout=3.0)
                    if isinstance(raw, bytes):
                        raw = raw.decode("utf-8")
                    data = json.loads(raw)
                    if data.get("type") == "error":
                        slow_error = data
            except TimeoutError:
                pass
            except ConnectionClosed as exc:
                slow_closed = True
                if exc.rcvd is not None:
                    close_code = exc.rcvd.code
                    close_reason = exc.rcvd.reason
                else:
                    close_reason = str(exc)
            assert slow_closed or slow_error is not None, (
                f"Медленный клиент не отключён: error={slow_error}, code={close_code}, reason={close_reason!r}"
            )
            if slow_error is not None:
                assert slow_error["code"] in ("SLOW_CLIENT", "CAMERA_DISABLED")
                _assert_cyrillic(slow_error["message"])
            if close_code in (1008, 1013) and close_reason:
                _assert_cyrillic(close_reason)
        finally:
            try:
                slow_ws.close()
            except Exception:
                pass
        counts_after_slow = (len(fast_frames["fast1"]), len(fast_frames["fast2"]))
        time.sleep(1.2)
        counts_final = (len(fast_frames["fast1"]), len(fast_frames["fast2"]))
        assert counts_final[0] > counts_after_slow[0]
        assert counts_final[1] > counts_after_slow[1]
    finally:
        fast_stop.set()
        for thread in threads:
            thread.join(timeout=5.0)
    assert not fast_errors, fast_errors
    for name in ("fast1", "fast2"):
        frames = fast_frames[name]
        assert len(frames) >= 4, f"{name}: слишком мало кадров телеметрии: {len(frames)}"
        for frame in frames:
            assert frame["type"] == "telemetry"
            assert frame["frame_id"] == "base_link"
            assert frame["joint_names"] == JOINTS
            assert len(frame["positions"]) == 7
            assert float(frame["stamp"]) > 0.0
            assert "motion" in frame and "simulation" in frame
        stamps = [float(frame["stamp"]) for frame in frames]
        assert all(b >= a - 1e-9 for a, b in zip(stamps, stamps[1:])), f"{name}: метки времени откатились"
        assert stamps[-1] > stamps[0], f"{name}: не получены свежие данные"
        server_times = [float(frame["server_time"]) for frame in frames]
        assert server_times[-1] > server_times[0]

    # 2. Форматы кадров камер по WebSocket: RGB PNG, глубина float32, точки XYZ float32.
    with ws_connect(
        f"{api.ws_url}/api/v1/ws/cameras/d455_top/rgb",
        max_size=None,
        proxy=None,
        open_timeout=5.0,
    ) as ws:
        rgb = json.loads(ws.recv(timeout=20.0))
    assert rgb["type"] == "frame" and rgb["stream"] == "rgb"
    assert rgb["encoding"] == "png" and rgb["mime"] == "image/png"
    assert (rgb["width"], rgb["height"]) == (640, 480)
    assert rgb["frame_id"] == "d455_top_optical_frame"
    assert float(rgb["stamp"]) > 0.0
    png = _decode_frame_base64(rgb)
    assert png.startswith(b"\x89PNG\r\n\x1a\n"), "RGB-кадр не PNG"
    width_png, height_png = struct.unpack(">II", png[16:24])
    assert (width_png, height_png) == (640, 480)

    with ws_connect(
        f"{api.ws_url}/api/v1/ws/cameras/d455_top/depth",
        max_size=None,
        proxy=None,
        open_timeout=5.0,
    ) as ws:
        depth = json.loads(ws.recv(timeout=20.0))
    assert depth["type"] == "frame" and depth["stream"] == "depth"
    assert depth["encoding"] == "float32le"
    assert depth["byte_order"] == "little-endian" and depth["units"] == "m"
    assert (depth["width"], depth["height"]) == (640, 480)
    assert depth["frame_id"] == "d455_top_optical_frame"
    depth_raw = _decode_frame_base64(depth)
    assert len(depth_raw) == 640 * 480 * 4
    depth_arr = np.frombuffer(depth_raw, dtype="<f4")
    finite_depth = depth_arr[np.isfinite(depth_arr)]
    assert finite_depth.size > 1000
    assert float(np.min(finite_depth)) > 0.0
    assert float(np.max(finite_depth)) <= 6.0 + 1e-3

    with ws_connect(
        f"{api.ws_url}/api/v1/ws/cameras/d455_top/points",
        max_size=None,
        proxy=None,
        open_timeout=5.0,
    ) as ws:
        points = json.loads(ws.recv(timeout=25.0))
    assert points["type"] == "frame" and points["stream"] == "points"
    assert points["encoding"] == "xyz_float32le"
    assert points["byte_order"] == "little-endian" and points["units"] == "m"
    assert points["point_step"] == 12 and points["row_step"] == 640 * 12
    assert [item["name"] for item in points["fields"][:3]] == ["x", "y", "z"]
    assert all(item["datatype"] == 7 for item in points["fields"][:3])
    points_raw = _decode_frame_base64(points)
    assert len(points_raw) == int(points["height"]) * int(points["row_step"])
    points_arr = np.frombuffer(points_raw, dtype="<f4").reshape(-1, 3)
    assert np.isfinite(points_arr).sum() > 100

    # 3. Выключенная камера: поток закрывается с явной русской ошибкой, затем включается обратно.
    with ws_connect(
        f"{api.ws_url}/api/v1/ws/cameras/d455_top/rgb",
        max_size=None,
        proxy=None,
        open_timeout=5.0,
    ) as ws:
        _ = json.loads(ws.recv(timeout=20.0))
        disabled = client.post("/api/v1/cameras/d455_top/disable", timeout=15.0)
        assert disabled.status_code == 200 and disabled.json()["enabled"] is False
        error_frame = None
        close_code = None
        close_reason = ""
        try:
            while True:
                raw = ws.recv(timeout=8.0)
                if isinstance(raw, bytes):
                    raw = raw.decode("utf-8")
                data = json.loads(raw)
                if data.get("type") == "error":
                    error_frame = data
                    break
        except ConnectionClosed as exc:
            if exc.rcvd is not None:
                close_code = exc.rcvd.code
                close_reason = exc.rcvd.reason
        assert error_frame is not None, (
            f"Выключение камеры не вызвало ошибку потока: code={close_code}, reason={close_reason!r}"
        )
        assert error_frame["code"] == "CAMERA_DISABLED"
        _assert_cyrillic(error_frame["message"])
    with ws_connect(
        f"{api.ws_url}/api/v1/ws/cameras/d455_top/rgb",
        max_size=None,
        proxy=None,
        open_timeout=5.0,
    ) as ws:
        error_frame = None
        try:
            while True:
                raw = ws.recv(timeout=5.0)
                if isinstance(raw, bytes):
                    raw = raw.decode("utf-8")
                data = json.loads(raw)
                if data.get("type") == "error":
                    error_frame = data
                    break
        except ConnectionClosed:
            pass
        assert error_frame is not None and error_frame["code"] == "CAMERA_DISABLED"
        _assert_cyrillic(error_frame["message"])
    enabled = client.post(
        "/api/v1/cameras/d455_top/enable",
        json_body={"points_enabled": True},
        timeout=20.0,
    )
    assert enabled.status_code == 200, enabled.text
    assert enabled.json()["enabled"] is True and enabled.json()["points_enabled"] is True
    _wait_until(
        lambda: client.get("/api/v1/cameras/d455_top/rgb", timeout=15.0).status_code == 200,
        timeout=25.0,
        step=0.3,
        message="возобновление потока RGB после включения",
    )

    # 4. Servo WebSocket: sequence, ttl, останов по истечении ttl и по потере соединения.
    _ensure_idle_unlocked(client)
    q_before = _robot_joints(client)
    drive_before = int(_motion_status(client)["drive_command_count"])
    stream_id = f"stage12-servo-{uuid.uuid4().hex[:6]}"
    with ws_connect(
        f"{api.ws_url}/api/v1/ws/servo?stream_id={stream_id}&timeout=1.2",
        max_size=None,
        proxy=None,
        open_timeout=5.0,
    ) as ws:
        ready = json.loads(ws.recv(timeout=8.0))
        assert ready["type"] == "ready" and ready["stream_id"] == stream_id
        sequence = 0
        moved = False
        q_moved = q_before
        deadline_move = time.monotonic() + 10.0
        while time.monotonic() < deadline_move:
            sequence += 1
            ws.send(
                json.dumps(
                    {
                        "type": "joints",
                        "sequence": sequence,
                        "ttl": 1.0,
                        "joint_names": ["joint1"],
                        "velocities": [0.35],
                    }
                )
            )
            ack = json.loads(ws.recv(timeout=5.0))
            assert ack["type"] == "ack" and ack["sequence"] == sequence, ack
            time.sleep(0.06)
            q_moved = _robot_joints(client)
            if max(abs(a - b) for a, b in zip(q_moved, q_before)) > 0.01:
                moved = True
                break
        assert moved, f"Servo не сдвинул робота за отведённое время: {q_before} -> {q_moved}"
        status = _motion_status(client)
        assert status["state"] == "SERVO" and status["servo_active"] is True
        assert status["servo_stream_id"] == stream_id
        assert int(status["drive_command_count"]) > drive_before
        # Повторный sequence отклоняется и не продвигает поток.
        ws.send(
            json.dumps(
                {
                    "type": "joints",
                    "sequence": sequence,
                    "ttl": 0.7,
                    "joint_names": ["joint1"],
                    "velocities": [0.35],
                }
            )
        )
        duplicate = json.loads(ws.recv(timeout=5.0))
        assert duplicate["type"] == "error" and duplicate["code"] == "SERVO_STALE_SEQUENCE", duplicate
        _assert_cyrillic(duplicate["message"])
        _wait_until(
            lambda: int(_motion_status(client)["servo_sequence"]) == sequence,
            timeout=5.0,
            step=0.05,
            message="фиксация sequence в Motion Manager",
        )
        # Команда с коротким ttl, затем ожидание истечения срока действия.
        sequence += 1
        ws.send(
            json.dumps(
                {
                    "type": "joints",
                    "sequence": sequence,
                    "ttl": 0.3,
                    "joint_names": ["joint1"],
                    "velocities": [0.35],
                }
            )
        )
        ack2 = json.loads(ws.recv(timeout=5.0))
        assert ack2["type"] == "ack"
        timeout_error = None
        close_reason = ""
        try:
            while timeout_error is None:
                raw = ws.recv(timeout=6.0)
                if isinstance(raw, bytes):
                    raw = raw.decode("utf-8")
                data = json.loads(raw)
                if data.get("type") == "error":
                    timeout_error = data
        except TimeoutError:
            pass
        except ConnectionClosed as exc:
            close_reason = exc.rcvd.reason if exc.rcvd is not None else str(exc)
        assert timeout_error is not None, f"Устаревшая команда Servo не отклонена: {close_reason}"
        assert timeout_error["code"] == "SERVO_TIMEOUT", timeout_error
        _assert_cyrillic(timeout_error["message"])
    # ROS-владелец остановил Servo по истечении ttl с подтверждением обратной связи.
    _wait_until(
        lambda: (
            lambda st: st["state"] in ("IDLE", "LOCKED") and st["stop_confirmed"] is True
        )(_motion_status(client)),
        timeout=60.0,
        step=0.1,
        message="останов Servo по истечении ttl",
    )
    _assert_cyrillic(_motion_status(client)["message"])

    # 5. Потеря соединения Servo приводит к STOPPING → IDLE с подтверждением, движение не продолжается.
    _ensure_idle_unlocked(client)
    q0 = _robot_joints(client)
    stream2 = f"stage12-drop-{uuid.uuid4().hex[:6]}"
    with ws_connect(
        f"{api.ws_url}/api/v1/ws/servo?stream_id={stream2}&timeout=1.5",
        max_size=None,
        proxy=None,
        open_timeout=5.0,
    ) as ws:
        ready = json.loads(ws.recv(timeout=8.0))
        assert ready["type"] == "ready" and ready["stream_id"] == stream2
        moving = False
        deadline_move = time.monotonic() + 10.0
        sequence_drop = 0
        while time.monotonic() < deadline_move and not moving:
            sequence_drop += 1
            ws.send(
                json.dumps(
                    {
                        "type": "joints",
                        "sequence": sequence_drop,
                        "ttl": 1.0,
                        "joint_names": ["joint1"],
                        "velocities": [0.35],
                    }
                )
            )
            ack = json.loads(ws.recv(timeout=5.0))
            assert ack["type"] == "ack"
            time.sleep(0.05)
            q_moving = _robot_joints(client)
            if max(abs(a - b) for a, b in zip(q_moving, q0)) > 0.005:
                moving = True
        assert moving, f"Servo не начал движение перед потерей соединения: {q0} -> {q_moving}"
        drive_moving = int(_motion_status(client)["drive_command_count"])
    seen_states: list[str] = []
    deadline = time.monotonic() + 60.0
    final_status = None
    while time.monotonic() < deadline:
        st = _motion_status(client)
        seen_states.append(str(st["state"]))
        if st["state"] in ("IDLE", "LOCKED") and st["stop_confirmed"] is True:
            final_status = st
            break
        time.sleep(0.03)
    assert final_status is not None, f"Останов после потери Servo не подтверждён: {seen_states[-10:]}"
    assert "STOPPING" in seen_states, f"Не наблюдался STOPPING после потери Servo: {seen_states}"
    assert final_status["state"] == "IDLE" and final_status["locked"] is False
    assert int(final_status["drive_command_count"]) > drive_moving
    time.sleep(0.8)
    q_after_loss = _robot_joints(client)
    assert max(abs(a - b) for a, b in zip(_robot_joints(client), q_after_loss)) < 0.01
    assert _motion_status(client)["state"] == "IDLE"

    # 6. Потеря соединения и попытка входа в LOCKED не снимают защёлку.
    latch = client.post(
        "/api/v1/motion/stop-and-lock",
        json_body={"reason": "Проверка защёлки при потере Servo"},
        timeout=45.0,
    )
    assert latch.status_code == 200 and latch.json()["locked"] is True
    with ws_connect(
        f"{api.ws_url}/api/v1/ws/servo?stream_id=servo-in-lock&timeout=1.0",
        max_size=None,
        proxy=None,
        open_timeout=5.0,
    ) as ws:
        error_frame = None
        try:
            while error_frame is None:
                raw = ws.recv(timeout=5.0)
                if isinstance(raw, bytes):
                    raw = raw.decode("utf-8")
                data = json.loads(raw)
                if data.get("type") == "error":
                    error_frame = data
        except ConnectionClosed:
            pass
        assert error_frame is not None and error_frame["code"] == "MOTION_LOCKED"
        _assert_cyrillic(error_frame["message"])
    status_locked = _motion_status(client)
    assert status_locked["state"] == "LOCKED" and status_locked["locked"] is True
    reset = client.post("/api/v1/motion/reset", json_body={"reason": "Снять блокировку"}, timeout=60.0)
    assert reset.status_code == 200, reset.text

    # 7. ROS-владелец останавливает Servo даже при отказе HTTP-процесса.
    _ensure_idle_unlocked(client)
    q0_http = _robot_joints(client)
    stream3 = f"stage12-httpfail-{uuid.uuid4().hex[:6]}"
    ws3 = ws_connect(
        f"{api.ws_url}/api/v1/ws/servo?stream_id={stream3}&timeout=0.8",
        max_size=None,
        proxy=None,
        open_timeout=5.0,
    )
    try:
        ready = json.loads(ws3.recv(timeout=8.0))
        assert ready["type"] == "ready"
        moving_http = False
        deadline_move = time.monotonic() + 10.0
        sequence_http = 0
        while time.monotonic() < deadline_move and not moving_http:
            sequence_http += 1
            ws3.send(
                json.dumps(
                    {
                        "type": "joints",
                        "sequence": sequence_http,
                        "ttl": 0.8,
                        "joint_names": ["joint1"],
                        "velocities": [0.35],
                    }
                )
            )
            ack = json.loads(ws3.recv(timeout=5.0))
            assert ack["type"] == "ack"
            time.sleep(0.05)
            if max(
                abs(a - b) for a, b in zip(_robot_joints(client), q0_http)
            ) > 0.003:
                moving_http = True
        assert moving_http, "Servo не начал движение перед отказом HTTP"
        assert _motion_status(client)["state"] == "SERVO"
        # Аварийно завершаем HTTP-процесс: соединение Servo теряется без finally-обработчика.
        api.stop(force=True)
        time.sleep(1.5)
    finally:
        try:
            ws3.close()
        except Exception:
            pass
    # Перезапускаем API и убеждаемся, что движение остановил сам Motion Manager по ttl.
    api.start()
    restarted = ApiClient(api.base_url)
    _wait_until(
        lambda: restarted.get("/api/v1/system/health", timeout=5.0).status_code == 200,
        timeout=25.0,
        step=0.25,
        message="API после аварийного завершения",
    )
    stopped_without_http = _wait_until(
        lambda: (
            lambda st: st if st["state"] in ("IDLE", "LOCKED") and st["stop_confirmed"] else None
        )(_motion_status(restarted)),
        timeout=60.0,
        step=0.1,
        message="останов Servo силами ROS-владельца при отказе HTTP",
    )
    assert stopped_without_http["state"] == "IDLE"
    time.sleep(0.8)
    q_http_after = _robot_joints(restarted)
    assert max(abs(a - b) for a, b in zip(q_http_after, _robot_joints(restarted))) < 0.01


# ---------------------------------------------------------------------------
# 12. Задачи: реальная отмена выполняющегося перемещения и потеря ROS
# ---------------------------------------------------------------------------


def _find_process_pid(partition: str, executable_suffix: str) -> Optional[int]:
    """Ищет PID процесса по GZ_PARTITION и суффиксу пути исполняемого файла."""
    needle = f"GZ_PARTITION={partition}".encode()
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        if pid == os.getpid():
            continue
        try:
            raw = (entry / "environ").read_bytes()
            cmdline = (entry / "cmdline").read_bytes().split(b"\x00")
        except (FileNotFoundError, ProcessLookupError, PermissionError, OSError):
            continue
        if needle not in raw.split(b"\x00"):
            continue
        for token in cmdline:
            text = token.decode("utf-8", errors="ignore")
            if text.endswith(executable_suffix) and "iiwa_planning" in text:
                return pid
    return None


def _start_long_trajectory(client: ApiClient, duration: float = 4.0) -> tuple[str, str, list[float]]:
    """Импортирует и запускает длинное реальное перемещение через Motion Manager."""
    q0 = _wait_joints_stable(client, timeout=20.0)
    q_mid = list(q0)
    q_mid[0] = _clamp_joint_value(q_mid[0] + 0.06)
    q_end = list(q0)
    q_end[0] = _clamp_joint_value(q_end[0] + 0.12)
    content = _trajectory_csv(
        [(0.0, q0), (duration / 2.0, q_mid), (duration, q_end)]
    )
    trajectory_id = _import_csv(client, content, source="test:tasks")
    response = client.post(
        f"/api/v1/trajectories/{trajectory_id}/execute",
        json_body={"mode": "plan_and_execute", "source": "test:tasks"},
        timeout=45.0,
    )
    assert response.status_code == 202, response.text
    accepted = response.json()
    return str(accepted["task_id"]), trajectory_id, q0


def _wait_executing_motion(client: ApiClient, task_id: str, q_start: list[float], timeout: float = 80.0) -> None:
    """Ждёт реального выполнения задачи: state EXECUTING и смещение суставов/команды приводу."""
    drive_before = None
    _wait_until(
        lambda: _task_get(client, task_id)["state"] == "running"
        and _motion_status(client)["state"] == "EXECUTING",
        timeout=timeout,
        step=0.05,
        message="состояние EXECUTING выполняющейся задачи",
    )
    _wait_until(
        lambda: max(abs(a - b) for a, b in zip(_robot_joints(client), q_start)) > 0.008,
        timeout=timeout,
        step=0.05,
        message="фактическое смещение суставов выполняющимся перемещением",
    )


# ---------------------------------------------------------------------------
# 11. Сброс мира Gazebo (выполняется после всех сценариев движения)
# ---------------------------------------------------------------------------


def test_13_simulation_reset_world_epoch(stack_and_api, api_without_ros) -> None:
    """POST simulation/reset сбрасывает мир и меняет эпоху; отказ ROS даёт 503."""
    _session, _api, client = stack_and_api
    no_ros, _server = api_without_ros
    before = client.get("/api/v1/simulation/status", timeout=15.0).json()
    epoch_before = int(before["epoch"])
    world_response = client.post("/api/v1/simulation/reset", timeout=60.0)
    assert world_response.status_code == 200, world_response.text
    world_data = world_response.json()
    assert world_data["success"] is True
    assert "сброшен" in world_data["message"].lower()
    _wait_until(
        lambda: (
            lambda d: d.get("consistent") is True
            and d.get("stale") is False
            and int(d.get("epoch", 0)) > epoch_before
        )(client.get("/api/v1/simulation/status", timeout=15.0).json()),
        timeout=60.0,
        step=0.3,
        message="согласование сцены после сброса мира",
    )
    after_reset = client.get("/api/v1/simulation/status", timeout=15.0).json()
    assert int(after_reset["epoch"]) > epoch_before
    _assert_error(no_ros.post("/api/v1/simulation/reset", json_body={}, timeout=10.0), 503)

# ---------------------------------------------------------------------------
# Потеря ROS-узла Motion Manager завершает общую сессию, поэтому выполняется последней.
# ---------------------------------------------------------------------------


def test_12_tasks_cancel_running_motion_and_ros_loss(stack_and_api, api_without_ros) -> None:
    """«Задачи»: отмена выполняющегося движения без раннего canceled, затем явная ошибка 503 при потере ROS."""
    session, api, client = stack_and_api
    no_ros, _server = api_without_ros
    _ensure_idle_unlocked(client)
    _ensure_ready_pose(client)
    tasks_list = client.get("/api/v1/tasks", timeout=15.0)
    assert tasks_list.status_code == 200 and tasks_list.json()["success"] is True
    assert isinstance(tasks_list.json()["tasks"], list)
    active_tasks = [
        item
        for item in tasks_list.json()["tasks"]
        if item.get("state") in ("queued", "running", "cancel_requested", "stopping")
    ]
    assert not active_tasks, (
        f"Перед запуском задачи этапа 12 остались активные задачи: {active_tasks}"
    )
    _assert_error(no_ros.get("/api/v1/tasks", timeout=10.0), 503)
    _assert_error(client.get("/api/v1/tasks/task-no-such", timeout=15.0), 404, "TASK_NOT_FOUND")
    _assert_error(client.get("/api/v1/tasks/task-no-such/result", timeout=15.0), 404, "TASK_NOT_FOUND")
    _assert_error(client.post("/api/v1/tasks/task-no-such/cancel", json_body={}, timeout=15.0), 404, "TASK_NOT_FOUND")
    task_id, trajectory_id, q_start = _start_long_trajectory(client, duration=4.0)
    _wait_executing_motion(client, task_id, q_start)

    cancel = client.post(
        f"/api/v1/tasks/{task_id}/cancel",
        json_body={"reason": "Отмена выполняющегося перемещения этапа 12"},
        timeout=20.0,
    )
    assert cancel.status_code == 200, cancel.text
    cancel_data = cancel.json()
    assert cancel_data["success"] is True and cancel_data["task_id"] == task_id
    assert cancel_data["state"] in ("cancel_requested", "stopping", "canceled")
    if cancel_data["state"] == "canceled":
        assert cancel_data["stop_confirmed"] is True
    else:
        assert cancel_data["cancel_requested"] is True
        assert cancel_data["stop_confirmed"] is False
        assert cancel_data["state"] != "canceled"

    seen: list[tuple[str, str, bool]] = []
    final_task = None
    final_status = None
    deadline = time.monotonic() + 60.0
    while time.monotonic() < deadline:
        task = _task_get(client, task_id)
        st = _motion_status(client)
        seen.append((str(task["state"]), str(st["state"]), bool(st["stop_confirmed"])))
        if task["state"] == "canceled":
            final_task = task
            final_status = st
            break
        time.sleep(0.03)
    assert final_task is not None, f"Задача не перешла в canceled: {seen[-15:]}"
    assert any(
        state in ("cancel_requested", "stopping", "running")
        for state, _motion_state, _confirmed in seen
    ), f"Не наблюдалось промежуточное состояние отмены: {seen}"
    assert all(
        not (state == "canceled" and not confirmed)
        for state, _motion_state, confirmed in seen
    ), f"canceled выдан до подтверждения останова: {seen}"
    assert final_status is not None
    assert final_status["state"] in ("IDLE", "LOCKED")
    assert final_status["stop_confirmed"] is True
    assert final_status["locked"] is False
    assert final_task["cancel_requested"] is True
    result = client.get(f"/api/v1/tasks/{task_id}/result", timeout=15.0)
    assert result.status_code == 200, result.text
    assert result.json()["state"] == "canceled"
    time.sleep(0.7)
    q_canceled = _robot_joints(client)
    time.sleep(0.5)
    q_after = _robot_joints(client)
    assert max(abs(a - b) for a, b in zip(q_canceled, q_after)) < 0.01, (
        "Движение продолжилось после подтверждённого canceled"
    )

    # Вторая задача: реальное выполнение и потеря ROS-узла Motion Manager до отмены.
    _ensure_idle_unlocked(client)
    task2, trajectory2, q_start2 = _start_long_trajectory(client, duration=4.0)
    _wait_executing_motion(client, task2, q_start2)
    motion_pid = _find_process_pid(session.partition, "/motion_manager")
    assert motion_pid is not None, "Не найден процесс motion_manager в изолированной сессии"
    os.kill(motion_pid, signal.SIGKILL)
    time.sleep(0.8)
    lost_cancel = client.post(
        f"/api/v1/tasks/{task2}/cancel",
        json_body={"reason": "Отмена при недоступном ROS"},
        timeout=20.0,
    )
    lost_data = _assert_error(lost_cancel, 503)
    assert lost_data.get("success") is False
    lost_get = client.get(f"/api/v1/tasks/{task2}", timeout=20.0)
    _assert_error(lost_get, 503)
    lost_result = client.get(f"/api/v1/tasks/{task2}/result", timeout=20.0)
    _assert_error(lost_result, 503)
