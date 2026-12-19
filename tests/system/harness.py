"""Изолированный стенд этапа 16 для интеграционного и аварийного сценариев.

Стенд запускает реальную симуляцию Gazebo, iiwa_web /api/v1, iiwa_visualization
и настоящий headless Chrome без DISPLAY, с уникальными ROS_DOMAIN_ID и
GZ_PARTITION, и сохраняет журналы и снимки в каталог артефактов запуска.
"""

from __future__ import annotations

import base64
import json
import math
import os
import shlex
import shutil
import signal
import site
import socket
import subprocess
import sys
import tempfile
import time
import uuid
from pathlib import Path
from typing import Any, Callable, Dict, Iterable, List, Optional

import httpx
import yaml
from websockets.sync.client import connect as ws_connect


REPO = Path(__file__).resolve().parents[2]
READY_MARKER = "Готовность симуляции Gazebo подтверждена"
CHROME = "/usr/bin/google-chrome"


def free_port() -> int:
    """Возвращает свободный TCP-порт на 127.0.0.1."""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return int(sock.getsockname()[1])


def port_is_free(host: str, port: int) -> bool:
    """Проверяет возможность повторно занять TCP-порт после остановки."""
    family = socket.AF_INET6 if ":" in host else socket.AF_INET
    with socket.socket(family, socket.SOCK_STREAM) as sock:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.bind((host, int(port)))
        except OSError:
            return False
    return True


def wait_port_free(host: str, port: int, timeout: float = 5.0) -> bool:
    """Ждёт освобождения порта после остановки собственного процесса."""
    deadline = time.monotonic() + max(0.0, float(timeout))
    while time.monotonic() < deadline:
        if port_is_free(host, port):
            return True
        time.sleep(0.05)
    return port_is_free(host, port)


def artifact_root(tmp_path: Path) -> Path:
    """Возвращает каталог артефактов текущего запуска."""
    explicit = os.environ.get("COBOT_TEST_ARTIFACTS", "").strip()
    root = Path(explicit) if explicit else Path(tmp_path) / "artifacts"
    for sub in ("results", "ros_logs", "braking_traces", "screenshots", "failure_frames"):
        (root / sub).mkdir(parents=True, exist_ok=True)
    return root


def save_contribution(root: Path, name: str, payload: Dict[str, Any]) -> Path:
    """Сохраняет вклад теста в results/ для объединения отчёта запуска."""
    target = Path(root) / "results" / f"{name}.json"
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(
        json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    return target


def workspace_setup_script() -> str:
    """Формирует префикс bash-скрипта с ROS 2 Jazzy и установленным workspace."""
    lines = ["set -e", "source /opt/ros/jazzy/setup.bash"]
    install_setup = REPO / "install" / "setup.bash"
    if not install_setup.is_file():
        raise AssertionError(
            "Рабочая область не собрана (нет install/setup.bash). "
            "Выполните colcon build --mixin release."
        )
    lines.append(f"source {shlex.quote(str(install_setup))}")
    return "\n".join(lines)


def _gz_launch_root_valid(root: Path) -> bool:
    """Проверяет наличие исполняемого файла и плагина gz-launch."""
    return (
        (root / "lib" / "gz" / "launch7" / "gz-launch").is_file()
        and (
            root
            / "lib"
            / "gz-launch-7"
            / "plugins"
            / "libgz-launch-websocket-server.so"
        ).is_file()
    )


def ensure_gz_launch_root(workdir: Path) -> Path:
    """Находит или извлекает официальный пакет gz_launch_vendor для сцены."""
    explicit = os.environ.get("IIWA_GZ_LAUNCH_ROOT", "").strip()
    candidates = [Path(explicit)] if explicit else []
    candidates.extend(
        [
            Path("/opt/ros/jazzy/opt/gz_launch_vendor"),
            Path("/opt/ros/jazzy/opt/gz_launch7_vendor"),
        ]
    )
    for candidate in candidates:
        if candidate and _gz_launch_root_valid(candidate):
            return candidate

    cache = Path(workdir) / "gz_launch_vendor"
    cache.mkdir(parents=True, exist_ok=True)
    download = subprocess.run(
        ["apt-get", "download", "ros-jazzy-gz-launch-vendor"],
        cwd=str(cache),
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=240.0,
    )
    if download.returncode != 0:
        raise AssertionError(
            "Не удалось получить официальный ros-jazzy-gz-launch-vendor для "
            "реального браузерного сценария. Установите пакет или задайте "
            "IIWA_GZ_LAUNCH_ROOT.\n"
            f"stdout:\n{download.stdout}\nstderr:\n{download.stderr}"
        )
    debs = sorted(cache.glob("ros-jazzy-gz-launch-vendor_*.deb"))
    assert debs, "apt-get download не создал deb-пакет gz-launch-vendor"
    extract = cache / "extract"
    if not extract.is_dir():
        unpacked = subprocess.run(
            ["dpkg-deb", "-x", str(debs[0]), str(extract)],
            capture_output=True,
            text=True,
            encoding="utf-8",
            timeout=120.0,
        )
        assert unpacked.returncode == 0, unpacked.stderr
    root = extract / "opt" / "ros" / "jazzy" / "opt" / "gz_launch_vendor"
    assert _gz_launch_root_valid(root), (
        f"В распакованном gz_launch_vendor нет websocket-плагина: {root}"
    )
    return root


def clean_runtime_env(workdir: Path, home: Path) -> Dict[str, str]:
    """Возвращает минимальное окружение стенда без DISPLAY и наследованных путей."""
    home.mkdir(parents=True, exist_ok=True)
    workdir.mkdir(parents=True, exist_ok=True)
    env: Dict[str, str] = {
        "HOME": str(home),
        "USER": os.environ.get("USER", "daniel"),
        "PATH": os.environ.get(
            "PATH",
            "/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin",
        ),
        "LANG": "C.UTF-8",
        "LC_ALL": "C.UTF-8",
        "PYTHONIOENCODING": "utf-8",
        "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
        "QT_QPA_PLATFORM": "offscreen",
    }
    python_paths = [
        path
        for path in os.environ.get("PYTHONPATH", "").split(os.pathsep)
        if path
    ]
    for path in (site.getusersitepackages(), *sys.path):
        if path and Path(path).is_dir() and path not in python_paths:
            python_paths.append(path)
    if python_paths:
        env["PYTHONPATH"] = os.pathsep.join(python_paths)
    # Сохраняем метку запуска, каталоги артефактов, журналов и временных файлов.
    for key in (
        "COBOT_TEST_RUN_ID",
        "COBOT_TEST_ARTIFACTS",
        "COBOT_TEST_RESULTS_DIR",
        "COBOT_TEST_PROFILE",
        "ROS_LOG_DIR",
        "ROS_HOME",
        "TMPDIR",
        "TMP",
        "TEMP",
    ):
        value = os.environ.get(key, "").strip()
        if value:
            env[key] = value
    if not env.get("TMPDIR"):
        tmp_dir = workdir / "tmp"
        tmp_dir.mkdir(parents=True, exist_ok=True)
        env["TMPDIR"] = str(tmp_dir)
    return env


def marker_pids(partition: str) -> List[int]:
    """Возвращает PID живых процессов с уникальным GZ_PARTITION."""
    needle = f"GZ_PARTITION={partition}".encode("utf-8")
    pids: List[int] = []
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


def wait_no_marker_pids(partition: str, timeout: float = 8.0) -> List[int]:
    """Ждёт завершения процессов сессии и добивает оставшиеся."""
    deadline = time.monotonic() + max(0.0, float(timeout))
    pids = marker_pids(partition)
    while pids and time.monotonic() < deadline:
        time.sleep(0.15)
        pids = marker_pids(partition)
    if pids:
        for pid in pids:
            try:
                os.kill(pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        time.sleep(0.2)
        pids = marker_pids(partition)
    return pids


def terminate_group(proc: subprocess.Popen, timeout: float = 8.0) -> None:
    """Завершает группу процессов сначала SIGINT, затем SIGTERM/SIGKILL."""
    if proc.poll() is not None:
        return
    for sig, wait_timeout in ((signal.SIGINT, timeout), (signal.SIGTERM, 3.0)):
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            return
        try:
            proc.wait(timeout=wait_timeout)
            return
        except subprocess.TimeoutExpired:
            continue
    try:
        os.killpg(proc.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    try:
        proc.wait(timeout=3.0)
    except subprocess.TimeoutExpired:
        pass


def wait_until(
    predicate: Callable[[], Any],
    *,
    timeout: float,
    interval: float = 0.1,
    message: str = "условие",
) -> Any:
    """Ждёт выполнения условия по таймауту (событие, а не фиксированная пауза)."""
    deadline = time.monotonic() + float(timeout)
    last_error: Optional[BaseException] = None
    last_value: Any = None
    while time.monotonic() < deadline:
        try:
            value = predicate()
            last_value = value
            if value:
                return value
        except BaseException as exc:  # noqa: BLE001
            last_error = exc
        time.sleep(interval)
    raise AssertionError(
        f"Не дождались: {message} за {timeout} с; "
        f"последнее значение={last_value!r}, ошибка={last_error!r}"
    )


def write_setting(
    target: Path,
    *,
    web_port: int,
    viewer: str = "web",
    web_enabled: bool = True,
    cameras: bool = True,
    world: Optional[str] = None,
) -> Path:
    """Создаёт тестовый файл настроек на основе установленного профиля."""
    source = (
        REPO
        / "install"
        / "iiwa_config"
        / "share"
        / "iiwa_config"
        / "config"
        / "setting.yaml"
    )
    assert source.is_file(), (
        f"Нет установленного профиля настроек: {source}. "
        "Выполните colcon build --mixin release."
    )
    data = yaml.safe_load(source.read_text(encoding="utf-8"))
    data.pop("profile", None)
    data["runtime"]["mode"] = "simulation"
    data["runtime"]["backend"] = "local"
    data["runtime"]["viewer"] = viewer
    data["foxglove"]["enabled"] = False
    data["foxglove"]["port"] = int(free_port())
    data["web"]["enabled"] = bool(web_enabled)
    data["web"]["host"] = "127.0.0.1"
    data["web"]["port"] = int(web_port)
    if world is not None:
        data["digital_twin"]["gazebo"]["world"] = world
    data["digital_twin"]["gazebo"]["cameras"] = [
        {
            "path": "pkg://iiwa_config/config/cameras/d455_hand.yaml",
            "enabled": bool(cameras),
            "points_enabled": bool(cameras),
        },
        {
            "path": "pkg://iiwa_config/config/cameras/d455_top.yaml",
            "enabled": bool(cameras),
            "points_enabled": bool(cameras),
        },
    ]
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(
        yaml.safe_dump(data, allow_unicode=True, sort_keys=False), encoding="utf-8"
    )
    return target


class ApiServer:
    """Клиент HTTP API /api/v1 с явными таймаутами."""

    def __init__(self, port: int) -> None:
        self.port = int(port)
        self.base_url = f"http://127.0.0.1:{self.port}"
        self.client = httpx.Client(base_url=self.base_url, timeout=30.0)

    def get(self, path: str, *, timeout: Optional[float] = None) -> httpx.Response:
        return self.client.get(path, timeout=timeout or 30.0)

    def post(
        self,
        path: str,
        payload: Optional[Dict[str, Any]] = None,
        *,
        timeout: Optional[float] = None,
    ) -> httpx.Response:
        return self.client.post(path, json=payload, timeout=timeout or 30.0)

    def close(self) -> None:
        self.client.close()

    def wait_ready(
        self, timeout: float = 90.0, *, require_cameras: bool = True
    ) -> Dict[str, Any]:
        """Ждёт готовности OpenAPI, ROS-моста, Motion Manager, планировщика и камер."""

        def check() -> Optional[Dict[str, Any]]:
            openapi = self.get("/openapi.json", timeout=2.0)
            if openapi.status_code != 200:
                return None
            health = self.get("/api/v1/system/health", timeout=4.0)
            sim = self.get("/api/v1/simulation/status", timeout=4.0)
            motion = self.get("/api/v1/motion/status", timeout=4.0)
            planners = self.get("/api/v1/planners", timeout=8.0)
            cameras = (
                self.get("/api/v1/cameras", timeout=6.0)
                if require_cameras
                else None
            )
            if not all(
                response.status_code == 200
                for response in (health, sim, motion, planners)
            ):
                return None
            if require_cameras and (cameras is None or cameras.status_code != 200):
                return None
            sim_data = sim.json()
            motion_data = motion.json()
            if (
                sim_data.get("consistent")
                and not sim_data.get("stale")
                and int(sim_data.get("revision", 0)) > 0
                and int(motion_data.get("revision", 0)) == int(sim_data.get("revision", 0))
            ):
                return {
                    "health": health.json(),
                    "simulation": sim_data,
                    "motion": motion_data,
                    "planners": planners.json(),
                    "cameras": cameras.json()
                    if cameras is not None and cameras.status_code == 200
                    else {},
                }
            return None

        return wait_until(
            check,
            timeout=timeout,
            interval=0.25,
            message="готовность REST API, Motion Manager и планировщика",
        )

    def motion_status(self) -> Dict[str, Any]:
        response = self.get("/api/v1/motion/status", timeout=10.0)
        assert response.status_code == 200, response.text
        return response.json()

    def joints(self) -> List[float]:
        response = self.get("/api/v1/robot/joints", timeout=10.0)
        assert response.status_code == 200, response.text
        positions = response.json().get("positions", [])
        assert len(positions) == 7, positions
        return [float(value) for value in positions]

    def task(self, task_id: str) -> Dict[str, Any]:
        response = self.get(f"/api/v1/tasks/{task_id}", timeout=10.0)
        assert response.status_code == 200, response.text
        return response.json()

    def wait_task(
        self,
        task_id: str,
        *,
        timeout: float = 90.0,
        states: Iterable[str] = ("succeeded", "failed", "canceled"),
    ) -> Dict[str, Any]:
        expected = set(states)

        def check() -> Optional[Dict[str, Any]]:
            data = self.task(task_id)
            return data if data.get("state") in expected else None

        return wait_until(
            check,
            timeout=timeout,
            interval=0.15,
            message=f"завершение задачи {task_id}",
        )


class LaunchSession:
    """Запущенная изолированная симуляция Gazebo с API и сценой."""

    def __init__(
        self,
        setting: Path,
        workdir: Path,
        *,
        name: str,
        artifacts: Path,
        viewer: str = "web",
        viz_port: int = 0,
        timeout: float = 45.0,
        extra_args: str = "",
        gz_launch_root: Optional[Path] = None,
    ) -> None:
        self.setting = Path(setting)
        self.workdir = Path(workdir)
        self.name = name
        self.artifacts = Path(artifacts)
        self.viewer = viewer
        self.viz_port = int(viz_port)
        self.log_path = self.artifacts / "ros_logs" / f"{name}-launch.log"
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        self.home = self.workdir / "home"
        self.env = clean_runtime_env(self.workdir, self.home)
        suffix = uuid.uuid4().hex[:10]
        public_domain = 140 + (uuid.uuid4().int % 50)
        drive_domain = 30 + (uuid.uuid4().int % 60)
        if drive_domain == public_domain:
            drive_domain = (drive_domain + 1) % 232
        self.domain = str(public_domain)
        self.drive_domain = str(drive_domain)
        self.partition = f"iiwa7_stage16_{name}_{suffix}"
        self.env.update(
            {
                "ROS_DOMAIN_ID": self.domain,
                "GZ_PARTITION": self.partition,
                "ROS_LOG_DIR": str(self.artifacts / "ros_logs"),
                "ROS_HOME": str(self.workdir / "ros_home"),
            }
        )
        if gz_launch_root is not None:
            self.env["IIWA_GZ_LAUNCH_ROOT"] = str(gz_launch_root)
        launch_args = (
            f"setting:={shlex.quote(str(self.setting))} "
            "runtime_mode:=simulation runtime_backend:=local "
            f"runtime_viewer:={viewer} rviz:=false "
            f"simulation_timeout:={float(timeout)} "
            "motion_manager:=true "
            f"motion_drive_domain:={self.drive_domain} "
        )
        if viewer == "web":
            launch_args += (
                "visualization:=true visualization_host:=127.0.0.1 "
                f"visualization_port:={self.viz_port} "
            )
        else:
            launch_args += "visualization:=false "
        if extra_args:
            launch_args += extra_args + " "
        script = (
            workspace_setup_script()
            + "\nexec ros2 launch iiwa_bringup iiwa.launch.py "
            + launch_args
            + "\n"
        )
        self._log_handle = open(self.log_path, "w", encoding="utf-8")
        self.proc = subprocess.Popen(
            ["/bin/bash", "--noprofile", "--norc", "-c", script],
            cwd=str(self.workdir),
            env=self.env,
            stdin=subprocess.DEVNULL,
            stdout=self._log_handle,
            stderr=subprocess.STDOUT,
            start_new_session=True,
            text=True,
            encoding="utf-8",
            errors="replace",
        )

    def log_text(self) -> str:
        """Возвращает текст журнала запуска."""
        try:
            return self.log_path.read_text(encoding="utf-8", errors="replace")
        except FileNotFoundError:
            return ""

    def wait_ready(self, timeout: float = 80.0) -> str:
        """Ждёт подтверждения готовности симуляции по событию в журнале."""
        deadline = time.monotonic() + float(timeout)
        while time.monotonic() < deadline:
            text = self.log_text()
            if READY_MARKER in text:
                return text
            if self.proc.poll() is not None:
                raise AssertionError(
                    "Запуск симуляции завершился до готовности "
                    f"(код {self.proc.returncode}).\nЖурнал:\n{text[-6000:]}"
                )
            time.sleep(0.15)
        raise AssertionError(
            f"Симуляция не подтвердила готовность за {timeout} с.\n"
            f"Журнал:\n{self.log_text()[-6000:]}"
        )

    def stop(self) -> List[int]:
        """Останавливает сессию и возвращает оставшиеся PID (должно быть пусто)."""
        terminate_group(self.proc, timeout=8.0)
        try:
            self._log_handle.close()
        except Exception:
            pass
        return wait_no_marker_pids(self.partition, timeout=8.0)


class BrowserSession:
    """Настоящий headless Chrome через CDP без DISPLAY."""

    def __init__(self, url: str, profile_dir: Path, log_path: Path) -> None:
        self.url = url
        self.profile_dir = Path(profile_dir)
        self.log_path = Path(log_path)
        self.port = free_port()
        self.proc: Optional[subprocess.Popen] = None
        self.log_handle: Any = None
        self.ws: Any = None
        self.counter = 0
        self.env: Dict[str, str] = {}
        self.chrome_tmp: Optional[Path] = None

    def start(self, timeout: float = 25.0) -> None:
        """Запускает Chrome без DISPLAY и подключается по CDP."""
        assert Path(CHROME).is_file(), f"Не найден браузер {CHROME}"
        self.profile_dir.mkdir(parents=True, exist_ok=True)
        self.chrome_tmp = Path(tempfile.mkdtemp(prefix="cobot16-chrome-", dir="/tmp"))
        env = {
            key: value
            for key, value in os.environ.items()
            if key not in ("DISPLAY", "WAYLAND_DISPLAY")
        }
        env["HOME"] = str(self.profile_dir)
        env["LIBGL_ALWAYS_SOFTWARE"] = "1"
        # Короткий путь TMPDIR нужен для Unix-сокета SingletonSocket Chrome.
        env["TMPDIR"] = str(self.chrome_tmp)
        env["TMP"] = str(self.chrome_tmp)
        env["TEMP"] = str(self.chrome_tmp)
        self.env = dict(env)
        self.log_handle = open(self.log_path, "w", encoding="utf-8")
        self.proc = subprocess.Popen(
            [
                CHROME,
                "--headless=new",
                "--no-sandbox",
                "--disable-dev-shm-usage",
                "--use-angle=swiftshader",
                "--enable-unsafe-swiftshader",
                "--ignore-gpu-blocklist",
                "--window-size=1280,800",
                "--hide-scrollbars",
                f"--remote-debugging-port={self.port}",
                "--remote-allow-origins=*",
                f"--user-data-dir={self.profile_dir}",
                self.url,
            ],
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
                raise AssertionError(
                    f"Chrome завершился до подключения CDP.\n{text[-3000:]}"
                )
            try:
                response = httpx.get(
                    f"http://127.0.0.1:{self.port}/json/list", timeout=1.0
                )
                pages = [
                    item
                    for item in response.json()
                    if item.get("type") == "page"
                    and str(item.get("url", "")).startswith("http://127.0.0.1")
                ]
                if pages:
                    page = pages[0]
                    break
            except Exception:
                pass
            time.sleep(0.2)
        assert page is not None, "Chrome не создал страницу для подключения CDP"
        ws_url = str(page["webSocketDebuggerUrl"]).replace("localhost", "127.0.0.1")
        self.ws = ws_connect(ws_url, max_size=32 * 1024 * 1024)
        self._call("Page.enable")
        self._call("Runtime.enable")
        self._call("Page.navigate", {"url": self.url})

    def _call(
        self,
        method: str,
        params: Optional[Dict[str, Any]] = None,
        timeout: float = 20.0,
    ) -> Dict[str, Any]:
        assert self.ws is not None, "CDP ещё не подключён"
        self.counter += 1
        request_id = self.counter
        self.ws.send(
            json.dumps({"id": request_id, "method": method, "params": params or {}})
        )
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
        raise AssertionError(f"CDP {method} не получил ответ за {timeout} с")

    def eval(self, expression: str, timeout: float = 20.0) -> Any:
        """Выполняет JavaScript на странице."""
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
            raise AssertionError(
                "Ошибка JavaScript в браузере: "
                + str(details.get("exception", {}).get("description") or details.get("text"))
            )
        return result.get("result", {}).get("value")

    def state(self) -> Dict[str, Any]:
        return self.eval(
            "(() => { if (!window.__viewer || !window.__viewer.getState) return null;"
            " return window.__viewer.getState(); })()"
        )

    def wait_until(
        self,
        predicate: Callable[[Any], bool],
        *,
        timeout: float = 35.0,
        interval: float = 0.2,
        message: str = "условие браузера",
    ) -> Any:
        def check() -> Any:
            value = self.state()
            try:
                return value if predicate(value) else None
            except Exception:
                return None

        return wait_until(
            check, timeout=timeout, interval=interval, message=message
        )

    def screenshot(self, path: Path) -> Path:
        """Сохраняет кадр страницы в PNG через CDP."""
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        result = self._call(
            "Page.captureScreenshot", {"format": "png", "fromSurface": True}
        )
        data = result.get("data")
        assert data, "CDP не вернул данные кадра"
        path.write_bytes(base64.b64decode(data))
        return path

    def close(self) -> None:
        """Закрывает WebSocket и Chrome."""
        if self.ws is not None:
            try:
                self.ws.close()
            except Exception:
                pass
            self.ws = None
        if self.proc is not None:
            terminate_group(self.proc, timeout=5.0)
            self.proc = None
        if self.log_handle is not None:
            try:
                self.log_handle.close()
            except Exception:
                pass
            self.log_handle = None
        if self.chrome_tmp is not None:
            shutil.rmtree(self.chrome_tmp, ignore_errors=True)
            self.chrome_tmp = None


def wait_viz_ready(viz_port: int, timeout: float = 45.0) -> Dict[str, Any]:
    """Ждёт готовности локального сервера сцены Gzweb."""

    def check() -> Optional[Dict[str, Any]]:
        response = httpx.get(
            f"http://127.0.0.1:{viz_port}/viewer/health", timeout=1.0
        )
        if response.status_code != 200:
            return None
        data = response.json()
        if data.get("ok") and data.get("gz_launch", {}).get("ready"):
            return data
        return None

    return wait_until(
        check,
        timeout=timeout,
        interval=0.2,
        message="готовность сервера сцены iiwa_visualization",
    )


def switch_helper_script() -> str:
    """Возвращает Python-скрипт управляемого переключателя контроллеров привода."""
    return r'''
import json
import sys
import time

import rclpy
from controller_manager_msgs.srv import SwitchController
from rclpy.node import Node


def main():
    rclpy.init()
    node = Node("stage16_switch_helper")
    client = node.create_client(
        SwitchController, "/controller_manager/switch_controller"
    )
    deadline = time.monotonic() + 20.0
    while not client.service_is_ready() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    if not client.service_is_ready():
        print(json.dumps({"ready": False, "error": "controller_manager недоступен"}), flush=True)
        return 1
    print(json.dumps({"ready": True}), flush=True)
    for line in sys.stdin:
        parts = line.strip().split()
        if not parts:
            continue
        op = parts[0]
        if op == "QUIT":
            break
        request = SwitchController.Request()
        request.strictness = SwitchController.Request.BEST_EFFORT
        if op == "OFF":
            request.deactivate_controllers = ["joint_state_broadcaster"]
        elif op == "ON":
            request.activate_controllers = ["joint_state_broadcaster"]
        else:
            print(json.dumps({"op": op, "ok": False, "error": "неизвестная операция"}), flush=True)
            continue
        future = client.call_async(request)
        deadline = time.monotonic() + 8.0
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.02)
        result = future.result() if future.done() else None
        print(
            json.dumps(
                {
                    "op": op,
                    "ok": bool(result.ok) if result is not None else False,
                    "error": "" if result is not None else "таймаут switch_controller",
                }
            ),
            flush=True,
        )
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
'''


class SwitchHelper:
    """Заранее подключённый клиент switch_controller в домене привода."""

    def __init__(self, workdir: Path, env: Dict[str, str], drive_domain: str) -> None:
        self.workdir = Path(workdir)
        self.env = dict(env)
        self.env["ROS_DOMAIN_ID"] = str(drive_domain)
        self.env["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
        self.workdir.mkdir(parents=True, exist_ok=True)
        self.script = self.workdir / "switch_helper.py"
        self.script.write_text(switch_helper_script(), encoding="utf-8")
        command = (
            workspace_setup_script()
            + f"\nexec python3 {shlex.quote(str(self.script))}\n"
        )
        self.proc = subprocess.Popen(
            ["/bin/bash", "--noprofile", "--norc", "-c", command],
            cwd=str(self.workdir),
            env=self.env,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            start_new_session=True,
            text=True,
            encoding="utf-8",
            errors="replace",
        )

    def wait_ready(self, timeout: float = 30.0) -> None:
        """Ждёт готовности сервиса переключения контроллеров."""
        deadline = time.monotonic() + timeout
        assert self.proc.stdout is not None
        while time.monotonic() < deadline:
            if self.proc.poll() is not None:
                raise AssertionError("Хелпер switch_controller завершился до готовности")
            line = self.proc.stdout.readline()
            if not line:
                time.sleep(0.05)
                continue
            line = line.strip()
            if not line.startswith("{"):
                continue
            data = json.loads(line)
            if data.get("ready"):
                return
            raise AssertionError(f"switch_controller недоступен: {data}")
        raise AssertionError("switch_controller не готов за отведённое время")

    def call(self, operation: str, timeout: float = 10.0) -> Dict[str, Any]:
        """Отправляет OFF/ON и ждёт ответа с таймаутом."""
        assert self.proc.stdin is not None and self.proc.stdout is not None
        if self.proc.poll() is not None:
            raise AssertionError("Хелпер switch_controller уже завершён")
        self.proc.stdin.write(operation + "\n")
        self.proc.stdin.flush()
        result: List[str] = []

        def reader() -> None:
            assert self.proc.stdout is not None
            line = self.proc.stdout.readline()
            if line:
                result.append(line.strip())

        import threading

        thread = threading.Thread(target=reader, daemon=True)
        thread.start()
        thread.join(timeout=timeout)
        if thread.is_alive() or not result:
            raise AssertionError(
                f"switch_controller {operation} не ответил за {timeout} с"
            )
        data = json.loads(result[0])
        assert data.get("ok") is True, f"switch_controller {operation} отклонён: {data}"
        return data

    def close(self) -> None:
        if self.proc.poll() is None:
            try:
                if self.proc.stdin is not None:
                    self.proc.stdin.write("QUIT\n")
                    self.proc.stdin.flush()
            except Exception:
                pass
            try:
                self.proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                terminate_group(self.proc, timeout=3.0)
        for stream in (self.proc.stdin, self.proc.stdout):
            try:
                if stream is not None:
                    stream.close()
            except Exception:
                pass


def run_cli(
    args: List[str],
    *,
    workdir: Path,
    extra_env: Optional[Dict[str, str]] = None,
    timeout: float = 30.0,
) -> subprocess.CompletedProcess[str]:
    """Запускает настоящий CLI cobot в окружении ROS 2 и workspace."""
    home = Path(workdir) / "cli_home"
    env = clean_runtime_env(Path(workdir), home)
    if extra_env:
        env.update(extra_env)
    script = (
        workspace_setup_script()
        + "\nexec "
        + shlex.join([os.environ.get("PYTHON", "/usr/bin/python3"), "-m", "cobot.cli", *args])
        + "\n"
    )
    return subprocess.run(
        ["/bin/bash", "--noprofile", "--norc", "-c", script],
        cwd=str(REPO),
        env=env,
        stdin=subprocess.DEVNULL,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=timeout,
    )


def probe_tf_frames(
    workdir: Path,
    env: Dict[str, str],
    *,
    timeout: float = 20.0,
) -> List[str]:
    """Считывает реальные кадры TF из /tf и /tf_static изолированной сессии."""
    workdir.mkdir(parents=True, exist_ok=True)
    script_path = workdir / "tf_probe.py"
    script_path.write_text(
        r'''
import json
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage


def main():
    timeout = float(sys.argv[1]) if len(sys.argv) > 1 else 15.0
    rclpy.init()
    node = Node("stage16_tf_probe")
    frames = set()

    def on_tf(msg):
        for transform in msg.transforms:
            frames.add(str(transform.child_frame_id))

    qos_static = QoSProfile(
        depth=20,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    node.create_subscription(TFMessage, "/tf", on_tf, 50)
    node.create_subscription(TFMessage, "/tf_static", on_tf, qos_static)
    required = {
        "base_link",
        "link1",
        "link2",
        "link3",
        "link4",
        "link5",
        "link6",
        "link7",
        "tcp",
    }
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if required <= frames:
            break
    print(json.dumps({"frames": sorted(frames), "required": sorted(required)}), flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
''',
        encoding="utf-8",
    )
    command = (
        workspace_setup_script()
        + f"\nexec python3 {shlex.quote(str(script_path))} {float(timeout)}\n"
    )
    result = subprocess.run(
        ["/bin/bash", "--noprofile", "--norc", "-c", command],
        cwd=str(workdir),
        env=env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=timeout + 15.0,
    )
    assert result.returncode == 0, (
        "Проба кадров TF завершилась ошибкой.\n"
        f"stdout:\n{result.stdout}\nstderr:\n{result.stderr}"
    )
    lines = [line for line in result.stdout.splitlines() if line.strip().startswith("{")]
    assert lines, f"Проба TF не вернула JSON: {result.stdout}\n{result.stderr}"
    data = json.loads(lines[-1])
    return [str(item) for item in data.get("frames", [])]


def copy_trace(artifacts: Path, tmp_dir: Path, trace_id: str) -> Optional[Path]:
    """Копирует трассу Motion Manager в каталог braking_traces запуска."""
    if not trace_id:
        return None
    source = Path(tmp_dir) / "iiwa_motion_traces" / f"{trace_id}.jsonl"
    if not source.is_file():
        return None
    target = Path(artifacts) / "braking_traces" / source.name
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_bytes(source.read_bytes())
    return target
