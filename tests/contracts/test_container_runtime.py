"""Контрактные тесты этапа 15: контейнеры и воспроизводимость.

Проверяются три сценария спецификации container-runtime на реальных
изолированных Docker-сборках и запусках, а также профильная проверка 15:
- «Варианты»: цепочка Ubuntu 24.04 → ros-core:jazzy → ros-base:jazzy → lwc →
  lwc с Gazebo; базовый образ без Gazebo и Webots, с MoveIt и API, метки OCI
  revision/version соответствуют рабочей копии; симуляционный образ содержит
  Gazebo и пакеты симуляции.
- «Рендеринг»: контейнер без DISPLAY и GPU для web и headless; web показывает
  сцену в браузере на клиенте, headless не открывает окон, оба профиля дают
  два свежих RGB-D потока; проверяются read-only настройки, проброс портов,
  сигналы и очистка только собственных контейнеров.
- «Версии»: устаревшая ревизия в метке образа отклоняется CLI с русским
  объяснением и предложением получить или пересобрать нужный образ; смена
  YAML настроек подходящего образа не требует сборки.
- Отдельно проверяются профили local/docker × web/gui/headless и протокол
  CPU/GPU (NVIDIA, Intel, AMD, CPU).
"""

from __future__ import annotations

import array
import base64
import json
import os
import re
import signal
import socket
import struct
import subprocess
import sys
import time
import urllib.request
import uuid
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Optional

import httpx
import pytest
import yaml
from websockets.sync.client import connect as ws_connect


REPO = Path(__file__).resolve().parents[2]
CYRILLIC = re.compile(r"[А-Яа-яЁё]")
BASE_IMAGE = "lwc-local:lwc-jazzy"
SIM_IMAGE = "lwc-local:lwc-gazebo-jazzy"
READY_MARKER = "Готовность симуляции Gazebo подтверждена"
CHROME = "/usr/bin/google-chrome"


@dataclass(frozen=True)
class Images:
    """Собранные образы этапа и их метки."""

    base: str
    sim: str
    base_id: str
    sim_id: str
    revision: str
    version: str


def _docker(
    *args: str,
    timeout: float = 120.0,
    check: bool = False,
    input_text: Optional[str] = None,
) -> subprocess.CompletedProcess[str]:
    """Запускает команду docker и возвращает результат."""
    result = subprocess.run(
        ["docker", *args],
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        timeout=timeout,
        input=input_text,
        check=False,
    )
    if check and result.returncode != 0:
        raise AssertionError(
            f"Команда docker {' '.join(args)} завершилась с кодом {result.returncode}.\n"
            f"stdout:\n{result.stdout[-4000:]}\nstderr:\n{result.stderr[-4000:]}"
        )
    return result


def _docker_inspect(ref: str) -> dict[str, Any]:
    """Возвращает разобранный docker inspect образа или контейнера."""
    result = _docker("inspect", ref, timeout=30.0)
    assert result.returncode == 0, f"Не найден объект Docker: {ref}\n{result.stderr}"
    data = json.loads(result.stdout)
    assert data and isinstance(data[0], dict)
    return data[0]


def _image_labels(ref: str) -> Optional[dict[str, str]]:
    """Возвращает метки образа или None, если образ отсутствует."""
    result = _docker(
        "image", "inspect", "--format", "{{json .Config.Labels}}", ref, timeout=30.0
    )
    if result.returncode != 0:
        return None
    raw = result.stdout.strip()
    if not raw or raw == "null":
        return {}
    labels = json.loads(raw)
    return labels if isinstance(labels, dict) else {}


def _git_revision() -> str:
    """Возвращает полную ревизию HEAD рабочей копии."""
    result = subprocess.run(
        ["git", "rev-parse", "HEAD"],
        cwd=REPO,
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=30.0,
    )
    assert result.returncode == 0, f"Не удалось получить ревизию git: {result.stderr}"
    return result.stdout.strip()


def _project_version() -> str:
    """Читает версию проекта из setup.py."""
    text = (REPO / "setup.py").read_text(encoding="utf-8")
    match = re.search(r'version\s*=\s*["\']([^"\']+)["\']', text)
    assert match, "В setup.py не найдена версия проекта"
    return match.group(1)


def _free_port() -> int:
    """Возвращает свободный TCP-порт на 127.0.0.1."""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return int(sock.getsockname()[1])


def _port_occupied(port: int) -> bool:
    """Проверяет, слушает ли кто-либо порт на 127.0.0.1."""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.settimeout(0.2)
        return sock.connect_ex(("127.0.0.1", int(port))) == 0


@pytest.fixture(scope="session")
def cli_env() -> dict[str, str]:
    """Окружение CLI после source ROS 2 и установленного workspace."""
    install = REPO / "install" / "setup.bash"
    assert install.is_file(), (
        "Не собран workspace (нет install/setup.bash); выполните colcon build --mixin release"
    )
    script = (
        "set -e\n"
        "source /opt/ros/jazzy/setup.bash\n"
        f"source '{install}'\n"
        f"'{sys.executable}' -c 'import json, os; print(json.dumps(dict(os.environ)))'\n"
    )
    result = subprocess.run(
        ["bash", "--noprofile", "--norc", "-c", script],
        cwd=REPO,
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=60.0,
    )
    assert result.returncode == 0, (
        "Не удалось получить окружение ROS 2 для CLI.\n"
        f"stdout:\n{result.stdout}\nstderr:\n{result.stderr}"
    )
    env = json.loads(result.stdout.strip().splitlines()[-1])
    env.setdefault("HOME", os.environ.get("HOME", "/tmp"))
    env["LANG"] = "C.UTF-8"
    env["LC_ALL"] = "C.UTF-8"
    env["PYTHONIOENCODING"] = "utf-8"
    return env


@pytest.fixture(scope="session")
def gz_launch_root(tmp_path_factory: pytest.TempPathFactory) -> Path:
    """Находит или распаковывает официальный gz_launch_vendor для локального web."""
    candidates = [
        Path("/opt/ros/jazzy/opt/gz_launch_vendor"),
        Path("/opt/ros/jazzy/opt/gz_launch7_vendor"),
    ]
    for candidate in candidates:
        executable = candidate / "lib" / "gz" / "launch7" / "gz-launch"
        plugin = candidate / "lib" / "gz-launch-7" / "plugins" / "libgz-launch-websocket-server.so"
        if executable.is_file() and plugin.is_file():
            return candidate
    tmp = tmp_path_factory.mktemp("gz_launch_vendor")
    download = subprocess.run(
        ["apt-get", "download", "ros-jazzy-gz-launch-vendor"],
        cwd=tmp,
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=180.0,
    )
    assert download.returncode == 0, (
        "Не удалось скачать ros-jazzy-gz-launch-vendor для локального web-профиля.\n"
        f"stdout:\n{download.stdout}\nstderr:\n{download.stderr}"
    )
    debs = sorted(tmp.glob("ros-jazzy-gz-launch-vendor_*.deb"))
    assert debs, "apt-get download не создал deb-пакет gz-launch-vendor"
    extract = tmp / "extract"
    unpacked = subprocess.run(
        ["dpkg-deb", "-x", str(debs[0]), str(extract)],
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=120.0,
    )
    assert unpacked.returncode == 0, unpacked.stderr
    root = extract / "opt" / "ros" / "jazzy" / "opt" / "gz_launch_vendor"
    executable = root / "lib" / "gz" / "launch7" / "gz-launch"
    plugin = root / "lib" / "gz-launch-7" / "plugins" / "libgz-launch-websocket-server.so"
    assert executable.is_file() and plugin.is_file(), (
        f"В распакованном gz_launch_vendor нет websocket-плагина: {root}"
    )
    return root


def _images_built_correctly(revision: str, version: str) -> bool:
    """Проверяет, что оба образа уже собраны из текущей ревизии и версии."""
    expected = {
        "org.opencontainers.image.revision": revision,
        "org.opencontainers.image.version": version,
    }
    for ref in (BASE_IMAGE, SIM_IMAGE):
        labels = _image_labels(ref)
        if labels is None:
            return False
        for key, value in expected.items():
            if labels.get(key) != value:
                return False
    return True


@pytest.fixture(scope="session")
def images(cli_env: dict[str, str], tmp_path_factory: pytest.TempPathFactory) -> Images:
    """Собирает цепочку образов через CLI и возвращает их метки."""
    for relative in (
        "docker/jazzy/ros-core/Dockerfile",
        "docker/jazzy/ros-base/Dockerfile",
        "docker/jazzy/lwc/Dockerfile",
        "docker/jazzy/lwc-gazebo/Dockerfile",
        ".dockerignore",
    ):
        assert (REPO / relative).is_file(), f"Не реализован файл контейнеров этапа: {relative}"

    revision = _git_revision()
    version = _project_version()
    log_path = tmp_path_factory.mktemp("container_runtime") / "docker_build.log"

    if not _images_built_correctly(revision, version):
        env = dict(cli_env)
        env.setdefault("HOME", os.environ.get("HOME", "/tmp"))
        with open(log_path, "w", encoding="utf-8") as log_handle:
            built = subprocess.run(
                [
                    sys.executable,
                    "-m",
                    "cobot.cli",
                    "docker-setup",
                    "--source",
                    "build",
                    "--variant",
                    "gazebo",
                    "--build-type",
                    "release",
                ],
                cwd=REPO,
                env=env,
                stdin=subprocess.DEVNULL,
                stdout=log_handle,
                stderr=subprocess.STDOUT,
                text=True,
                encoding="utf-8",
                timeout=3600.0,
            )
        if built.returncode != 0:
            tail = log_path.read_text(encoding="utf-8", errors="replace")[-8000:]
            raise AssertionError(
                "Сборка цепочки образов через cobot docker-setup не удалась "
                f"(код {built.returncode}).\nЖурнал:\n{tail}"
            )

    for label, ref in (("базовый", BASE_IMAGE), ("симуляционный", SIM_IMAGE)):
        labels = _image_labels(ref)
        assert labels is not None, f"{label} образ не найден после сборки: {ref}"
        assert labels.get("org.opencontainers.image.revision") == revision, (
            f"Ревизия {label} образа {ref} не соответствует HEAD: "
            f"{labels.get('org.opencontainers.image.revision')!r} != {revision!r}"
        )
        assert labels.get("org.opencontainers.image.version") == version, (
            f"Версия {label} образа {ref} не соответствует проекту: "
            f"{labels.get('org.opencontainers.image.version')!r} != {version!r}"
        )

    base_info = _docker_inspect(BASE_IMAGE)
    sim_info = _docker_inspect(SIM_IMAGE)
    return Images(
        base=BASE_IMAGE,
        sim=SIM_IMAGE,
        base_id=str(base_info.get("Id", "")),
        sim_id=str(sim_info.get("Id", "")),
        revision=revision,
        version=version,
    )


def _write_config(
    tmp_path: Path,
    *,
    name: str = "cobot-setting.test.yaml",
    web_port: Optional[int] = None,
    foxglove_enabled: bool = False,
    cameras: bool = True,
    world: str = "pkg://iiwa_description/gazebo/worlds/workspace.sdf",
    runtime: Optional[dict[str, Any]] = None,
) -> Path:
    """Создаёт временный YAML настроек с уникальными портами и камерами."""
    data = yaml.safe_load((REPO / "cobot-setting.yaml").read_text(encoding="utf-8"))
    data["runtime"].update(runtime or {})
    data["web"]["enabled"] = True
    data["web"]["host"] = "0.0.0.0"
    data["web"]["port"] = int(web_port if web_port is not None else _free_port())
    data["foxglove"]["enabled"] = bool(foxglove_enabled)
    data["foxglove"]["port"] = int(_free_port())
    data["digital_twin"]["gazebo"]["world"] = world
    for camera in data["digital_twin"]["gazebo"]["cameras"]:
        camera["enabled"] = bool(cameras)
    path = tmp_path / name
    path.write_text(yaml.safe_dump(data, allow_unicode=True, sort_keys=False), encoding="utf-8")
    return path


def _cli_env(
    base_env: dict[str, str],
    tmp_path: Path,
    config: Path,
    *,
    extra: Optional[dict[str, str]] = None,
    no_display: bool = False,
) -> dict[str, str]:
    """Готовит изолированное окружение одного запуска CLI."""
    env = dict(base_env)
    env["COBOT_STATE_DIR"] = str(tmp_path / "state")
    env["COBOT_SETTINGS"] = str(config)
    env["COBOT_NO_BROWSER"] = "1"
    if no_display:
        env.pop("DISPLAY", None)
        env.pop("WAYLAND_DISPLAY", None)
    if extra:
        env.update(extra)
    return env


def _start_cli(
    env: dict[str, str],
    *args: str,
    log_path: Path,
) -> tuple[subprocess.Popen[str], Any]:
    """Запускает CLI в фоне, перенаправляя вывод в журнал."""
    log_handle = open(log_path, "w", encoding="utf-8")
    proc = subprocess.Popen(
        [sys.executable, "-m", "cobot.cli", *args],
        cwd=str(REPO),
        env=env,
        stdin=subprocess.DEVNULL,
        stdout=log_handle,
        stderr=subprocess.STDOUT,
        text=True,
        encoding="utf-8",
    )
    return proc, log_handle


def _log_tail(path: Path, limit: int = 6000) -> str:
    """Возвращает хвост журнала запуска."""
    try:
        return path.read_text(encoding="utf-8", errors="replace")[-limit:]
    except FileNotFoundError:
        return ""


def _wait_proc_or_http(
    proc: subprocess.Popen[str],
    log_path: Path,
    url: str,
    *,
    timeout: float = 150.0,
) -> None:
    """Ждёт ответа HTTP, проверяя, что процесс CLI ещё жив."""
    deadline = time.monotonic() + timeout
    last_error = "нет ответа"
    while time.monotonic() < deadline:
        if proc.poll() is not None:
            raise AssertionError(
                f"CLI завершился до готовности (код {proc.returncode}).\n"
                f"Журнал:\n{_log_tail(log_path)}"
            )
        try:
            response = httpx.get(url, timeout=1.0)
            if response.status_code == 200:
                return
            last_error = f"HTTP {response.status_code}"
        except Exception as exc:
            last_error = str(exc)
        time.sleep(0.25)
    raise AssertionError(
        f"Не дождались {url} за {timeout:.0f} с ({last_error}).\n"
        f"Журнал:\n{_log_tail(log_path)}"
    )


def _stop_cli(
    env: dict[str, str],
    proc: subprocess.Popen[str],
    log_handle: Any,
    *,
    timeout: float = 40.0,
) -> tuple[int, str]:
    """Останавливает экземпляр командой cobot stop и возвращает код и вывод."""
    stopped = subprocess.run(
        [sys.executable, "-m", "cobot.cli", "stop"],
        cwd=str(REPO),
        env=env,
        stdin=subprocess.DEVNULL,
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=timeout,
    )
    assert stopped.returncode == 0, (
        f"cobot stop завершился с кодом {stopped.returncode}.\n"
        f"stdout:\n{stopped.stdout}\nstderr:\n{stopped.stderr}"
    )
    try:
        proc.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait(timeout=5.0)
        raise AssertionError("CLI не завершился после cobot stop")
    log_handle.close()
    return proc.returncode or 0, stopped.stdout + stopped.stderr


def _wait_cameras(port: int, timeout: float = 60.0) -> list[dict[str, Any]]:
    """Ждёт появления двух доступных камер в API /api/v1."""
    deadline = time.monotonic() + timeout
    last = None
    while time.monotonic() < deadline:
        try:
            response = httpx.get(f"http://127.0.0.1:{port}/api/v1/cameras", timeout=5.0)
            if response.status_code == 200:
                data = response.json()
                last = data
                cameras = data.get("cameras") or []
                ids = {str(item.get("id")) for item in cameras if item.get("available")}
                if {"d455_top", "d455_hand"} <= ids:
                    return cameras
        except Exception as exc:
            last = str(exc)
        time.sleep(0.4)
    raise AssertionError(f"Не дождались двух доступных камер за {timeout:.0f} с: {last}")


def _fetch_stream(port: int, camera_id: str, stream: str) -> dict[str, Any]:
    """Запрашивает свежий кадр потока камеры через /api/v1."""
    response = httpx.get(
        f"http://127.0.0.1:{port}/api/v1/cameras/{camera_id}/{stream}",
        timeout=10.0,
    )
    assert response.status_code == 200, (
        f"Поток {camera_id}/{stream} недоступен: HTTP {response.status_code} {response.text[:500]}"
    )
    data = response.json()
    assert data.get("success") is True, data
    return data


def _decode_depth(data: dict[str, Any]) -> list[float]:
    """Декодирует глубину float32 little-endian и возвращает конечные значения."""
    assert data.get("encoding") == "float32le", data.get("encoding")
    raw = base64.b64decode(data["data"])
    width = int(data["width"])
    height = int(data["height"])
    assert len(raw) == width * height * 4
    values = array.array("f")
    values.frombytes(raw)
    if sys.byteorder != "little":
        values.byteswap()
    return [float(value) for value in values if value == value and abs(value) != float("inf")]


def _assert_two_fresh_rgbd(port: int, timeout: float = 45.0) -> dict[str, Any]:
    """Проверяет два свежих RGB-D потока обеих камер."""
    _wait_cameras(port, timeout=timeout)
    previous: dict[tuple[str, str], float] = {}
    latest: dict[str, Any] = {}
    deadline = time.monotonic() + timeout
    target_streams = [
        (camera_id, stream)
        for camera_id in ("d455_top", "d455_hand")
        for stream in ("rgb", "depth")
    ]
    while time.monotonic() < deadline:
        updated = False
        for camera_id, stream in target_streams:
            try:
                frame = _fetch_stream(port, camera_id, stream)
            except AssertionError:
                continue
            stamp = float(frame.get("stamp", 0.0))
            key = (camera_id, stream)
            if stream == "rgb":
                assert frame.get("width") == 640 and frame.get("height") == 480, frame
                assert frame.get("encoding") == "png" and frame.get("mime") == "image/png", frame
                assert len(frame.get("data", "")) > 100, f"Пустой RGB кадр {camera_id}"
            else:
                assert frame.get("width") == 640 and frame.get("height") == 480, frame
                finite = _decode_depth(frame)
                assert finite, f"Нет конечных значений глубины {camera_id}"
                assert any(value > 0.0 for value in finite), (
                    f"Глубина {camera_id} не содержит положительных расстояний"
                )
            if key not in previous:
                previous[key] = stamp
            elif stamp > previous[key]:
                previous[key] = stamp
                updated = True
            latest[key] = frame
        if len(previous) == len(target_streams) and updated and all(
            latest.get(key) is not None for key in target_streams
        ):
            # Убеждаемся, что обновление произошло по всем четырём потокам.
            if all(float(latest[key]["stamp"]) > 0.0 for key in target_streams):
                break
        time.sleep(0.5)
    else:
        raise AssertionError(f"Не получены свежие обновления RGB-D потоков: {sorted(previous)}")

    # Второй замер подтверждает, что каждый из четырёх потоков обновился.
    stamps_first = {key: float(latest[key]["stamp"]) for key in target_streams}
    deadline = time.monotonic() + timeout
    updated_keys: set[tuple[str, str]] = set()
    while time.monotonic() < deadline and updated_keys != set(target_streams):
        for camera_id, stream in target_streams:
            key = (camera_id, stream)
            try:
                frame = _fetch_stream(port, camera_id, stream)
            except AssertionError:
                continue
            if float(frame.get("stamp", 0.0)) > stamps_first[key]:
                latest[key] = frame
                updated_keys.add(key)
        time.sleep(0.35)
    assert updated_keys == set(target_streams), (
        f"Потоки не обновились: не хватает {sorted(set(target_streams) - updated_keys)}"
    )
    return {
        f"{camera_id}/{stream}": {
            "stamp": float(latest[(camera_id, stream)]["stamp"]),
            "width": latest[(camera_id, stream)]["width"],
            "height": latest[(camera_id, stream)]["height"],
        }
        for camera_id, stream in target_streams
    }


def _container_env(inspect_data: dict[str, Any]) -> dict[str, str]:
    """Разбирает список переменных окружения контейнера в словарь."""
    result: dict[str, str] = {}
    for item in inspect_data.get("Config", {}).get("Env", []) or []:
        if "=" in str(item):
            key, value = str(item).split("=", 1)
            result[key] = value
    return result


def _assert_no_display_no_gpu(inspect_data: dict[str, Any], *, expect_software: bool = True) -> None:
    """Проверяет отсутствие DISPLAY, X11-сокета и устройств GPU у контейнера."""
    env = _container_env(inspect_data)
    assert "DISPLAY" not in env, f"В контейнере не должно быть DISPLAY: {env.get('DISPLAY')!r}"
    assert "WAYLAND_DISPLAY" not in env, "В контейнере не должно быть WAYLAND_DISPLAY"
    mounts = inspect_data.get("Mounts", []) or []
    assert not any(
        str(mount.get("Destination", "")).startswith("/tmp/.X11-unix") for mount in mounts
    ), f"В контейнер без дисплея смонтирован X11-сокет: {mounts}"
    host_config = inspect_data.get("HostConfig", {}) or {}
    assert not host_config.get("Devices"), (
        f"В CPU-профиль контейнера переданы устройства GPU: {host_config.get('Devices')}"
    )
    if expect_software:
        assert env.get("LIBGL_ALWAYS_SOFTWARE") == "1", env
        assert env.get("GALLIUM_DRIVER") == "llvmpipe", env


def _assert_config_mount_read_only(inspect_data: dict[str, Any]) -> dict[str, Any]:
    """Проверяет, что настройки смонтированы в контейнер только для чтения."""
    mounts = inspect_data.get("Mounts", []) or []
    matches = [
        mount
        for mount in mounts
        if str(mount.get("Destination", "")) == "/ros2_ws/cobot-setting.yaml"
    ]
    assert matches, f"Настройки не смонтированы в контейнер: {mounts}"
    mount = matches[0]
    assert mount.get("RW") is False, f"Настройки смонтированы на запись: {mount}"
    return mount


def _assert_port_published(inspect_data: dict[str, Any], port: int) -> None:
    """Проверяет проброс порта в контейнер."""
    bindings = inspect_data.get("HostConfig", {}).get("PortBindings", {}) or {}
    assert f"{int(port)}/tcp" in bindings, (
        f"Порт {port} не проброшен; доступные пробросы: {sorted(bindings)}"
    )


def _instance_state(env: dict[str, str]) -> dict[str, Any]:
    """Читает файл состояния экземпляра CLI."""
    path = Path(env["COBOT_STATE_DIR"]) / "instance.json"
    assert path.is_file(), f"Нет файла состояния экземпляра: {path}"
    return json.loads(path.read_text(encoding="utf-8"))


def _wait_container_absent(name: str, timeout: float = 20.0) -> None:
    """Ждёт исчезновения контейнера после остановки."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        result = _docker("ps", "-a", "--filter", f"name=^{re.escape(name)}$", "--format", "{{.Names}}")
        if not result.stdout.strip():
            return
        time.sleep(0.2)
    raise AssertionError(f"Контейнер {name} остался после остановки")


class _Browser:
    """Минимальный клиент headless Chrome по CDP для проверки сцены."""

    def __init__(self, url: str, profile_dir: Path, log_path: Path) -> None:
        self.url = url
        self.profile_dir = profile_dir
        self.log_path = log_path
        self.port = _free_port()
        self.proc: Optional[subprocess.Popen[str]] = None
        self.log_handle: Any = None
        self.ws: Any = None
        self.counter = 0

    def start(self, timeout: float = 20.0) -> None:
        """Запускает Chrome без DISPLAY и подключается к странице."""
        self.profile_dir.mkdir(parents=True, exist_ok=True)
        env = {k: v for k, v in os.environ.items() if k not in ("DISPLAY", "WAYLAND_DISPLAY")}
        env["HOME"] = str(self.profile_dir)
        env["LIBGL_ALWAYS_SOFTWARE"] = "1"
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
                raise AssertionError(
                    f"Chrome завершился до подключения CDP.\n{_log_tail(self.log_path, 3000)}"
                )
            try:
                response = httpx.get(f"http://127.0.0.1:{self.port}/json/list", timeout=1.0)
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
        assert page is not None, "Chrome не создал страницу для CDP"
        ws_url = str(page["webSocketDebuggerUrl"]).replace("localhost", "127.0.0.1")
        self.ws = ws_connect(ws_url, max_size=16 * 1024 * 1024)
        self._call("Page.enable")
        self._call("Runtime.enable")
        self._call("Page.navigate", {"url": self.url})

    def _call(self, method: str, params: Optional[dict[str, Any]] = None, timeout: float = 10.0) -> dict:
        """Вызывает метод CDP и возвращает результат."""
        assert self.ws is not None
        self.counter += 1
        request_id = self.counter
        self.ws.send(json.dumps({"id": request_id, "method": method, "params": params or {}}))
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            raw = self.ws.recv(timeout=max(0.05, deadline - time.monotonic()))
            message = json.loads(raw)
            if message.get("id") == request_id:
                if "error" in message:
                    raise AssertionError(f"Ошибка CDP {method}: {message['error']}")
                return message.get("result", {})
        raise AssertionError(f"CDP {method} не ответил за {timeout} с")

    def eval(self, expression: str) -> Any:
        """Выполняет JavaScript на странице."""
        result = self._call(
            "Runtime.evaluate",
            {
                "expression": expression,
                "returnByValue": True,
                "awaitPromise": True,
                "userGesture": True,
            },
        )
        if result.get("exceptionDetails"):
            raise AssertionError(f"Ошибка JavaScript: {result['exceptionDetails']}")
        return result.get("result", {}).get("value")

    def close(self) -> None:
        """Закрывает WebSocket и Chrome."""
        if self.ws is not None:
            try:
                self.ws.close()
            except Exception:
                pass
            self.ws = None
        if self.proc is not None and self.proc.poll() is None:
            try:
                os.killpg(self.proc.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                self.proc.wait(timeout=5.0)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(self.proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                self.proc.wait(timeout=3.0)
        if self.log_handle is not None:
            try:
                self.log_handle.close()
            except Exception:
                pass
            self.log_handle = None


def _check_web_scene(url: str, tmp_path: Path, timeout: float = 45.0) -> str:
    """Открывает сцену в headless Chrome и ждёт загрузки робота и patron."""
    browser = _Browser(url, tmp_path / "chrome_profile", tmp_path / "chrome.log")
    browser.start()
    try:
        deadline = time.monotonic() + timeout
        state = None
        while time.monotonic() < deadline:
            state = browser.eval(
                "(() => { if (!window.__viewer || !window.__viewer.getState) return null;"
                " return window.__viewer.getState(); })()"
            )
            if (
                isinstance(state, dict)
                and state.get("connection") == "connected"
                and state.get("models", {}).get("robot_loaded")
                and state.get("models", {}).get("patron_loaded")
            ):
                break
            time.sleep(0.35)
        else:
            raise AssertionError(
                f"Сцена не загрузилась в браузере за {timeout:.0f} с: "
                f"{json.dumps(state, ensure_ascii=False)[:2000]}"
            )
        body = str(browser.eval("document.body.innerText") or "")
        assert CYRILLIC.search(body), "Клиент сцены не содержит русского интерфейса"
        state = browser.eval(
            "(() => window.__viewer && window.__viewer.getState ? window.__viewer.getState() : null)()"
        )
        path = tmp_path / "browser-scene.json"
        path.write_text(json.dumps(state, ensure_ascii=False, indent=2), encoding="utf-8")
        return body
    finally:
        browser.close()


# ---------------------------------------------------------------------------
# «Варианты»
# ---------------------------------------------------------------------------


def test_variants_base_and_sim_images_composition(images: Images) -> None:
    """Базовый образ без Gazebo/Webots с MoveIt и API; симуляционный — с Gazebo."""
    # Проверяем разнесение зависимостей package.xml.
    bringup_xml = (REPO / "src" / "iiwa_bringup" / "package.xml").read_text(encoding="utf-8")
    for dep in ("ros_gz_sim", "ros_gz_bridge", "ros_gz_image", "gz_ros2_control"):
        assert dep not in bringup_xml, (
            f"Физический iiwa_bringup/package.xml не должен требовать Gazebo: {dep}"
        )
    assert "iiwa_simulation" not in bringup_xml, (
        "Физический iiwa_bringup/package.xml не должен зависеть от iiwa_simulation"
    )
    assert "iiwa_visualization" not in bringup_xml, (
        "Физический iiwa_bringup/package.xml не должен зависеть от iiwa_visualization"
    )
    sim_xml = (REPO / "src" / "iiwa_simulation" / "package.xml").read_text(encoding="utf-8")
    for dep in ("ros_gz_sim", "ros_gz_bridge", "ros_gz_image", "gz_ros2_control"):
        assert f"<exec_depend>{dep}</exec_depend>" in sim_xml, (
            f"Симуляционный iiwa_simulation/package.xml должен объявлять {dep}"
        )
    utils_xml = (REPO / "src" / "iiwa_utils" / "package.xml").read_text(encoding="utf-8")
    assert "webots" not in utils_xml.lower(), (
        "Физический профиль не должен требовать пакеты Webots в iiwa_utils/package.xml"
    )

    # Реальный состав базового образа.
    probe = r"""
set -e
. /etc/os-release
printf 'OS_VERSION=%s\n' "$VERSION_ID"
printf 'ROS_DISTRO=%s\n' "${ROS_DISTRO:-}"
python3 - <<'PY'
import importlib.util, json, shutil, subprocess
pkgs = subprocess.run(['ros2', 'pkg', 'list'], capture_output=True, text=True, check=True).stdout.splitlines()
dpkg = subprocess.run(['dpkg-query', '-W', '-f=${Package}\n'], capture_output=True, text=True, check=False).stdout.splitlines()
gz_sim = subprocess.run(['gz', 'sim', '--versions'], capture_output=True, text=True)
print(json.dumps({
    'pkgs': pkgs,
    'dpkg': dpkg,
    'gz': shutil.which('gz'),
    'gzserver': shutil.which('gzserver'),
    'webots': shutil.which('webots'),
    'gz_sim_rc': gz_sim.returncode,
    'modules': {
        name: importlib.util.find_spec(name) is not None
        for name in (
            'ros_gz_sim', 'ros_gz_bridge', 'ros_gz_image',
            'gz_ros2_control', 'gz.transport13',
        )
    },
}, ensure_ascii=False))
PY
"""
    base_probe = _docker(
        "run", "--rm", images.base, "bash", "-lc", probe, timeout=120.0
    )
    assert base_probe.returncode == 0, base_probe.stderr
    probe_lines = base_probe.stdout.strip().splitlines()
    base_data = json.loads(probe_lines[-1])
    for line in probe_lines[:-1]:
        if line.startswith("OS_VERSION="):
            base_data["OS_VERSION"] = line.split("=", 1)[1]
        elif line.startswith("ROS_DISTRO="):
            base_data["ROS_DISTRO"] = line.split("=", 1)[1]
    assert base_data["OS_VERSION"] == "24.04", base_data["OS_VERSION"]
    assert base_data["ROS_DISTRO"] == "jazzy", base_data["ROS_DISTRO"]
    assert base_data["webots"] is None, "В базовом образе не должно быть Webots"
    assert base_data["gzserver"] is None, "В базовом образе не должно быть gzserver"
    assert base_data["gz_sim_rc"] != 0, "В базовом образе доступен gz sim (симулятор Gazebo)"
    assert base_data["modules"] == {
        "ros_gz_sim": False,
        "ros_gz_bridge": False,
        "ros_gz_image": False,
        "gz_ros2_control": False,
        "gz.transport13": False,
    }, f"В базовом образе импортируются модули Gazebo: {base_data['modules']}"
    # Библиотеки sdformat/gz-math/tools/gz-cmake приходят транзитивно из
    # ROS 2 hardware_interface и не являются симулятором; запрещаем пакеты
    # симулятора, транспорта, рендера и плагинов Gazebo и Webots.
    forbidden_pkgs = {
        "ros_gz_sim",
        "ros_gz_bridge",
        "ros_gz_image",
        "ros_gz_interfaces",
        "gz_ros2_control",
        "gz_sim_vendor",
        "gz_gui_vendor",
        "gz_rendering_vendor",
        "gz_transport_vendor",
        "gz_sensors_vendor",
        "gz_physics_vendor",
        "gz_plugin_vendor",
        "gz_msgs_vendor",
        "gz_fuel_tools_vendor",
    }
    bad_pkgs = [name for name in base_data["pkgs"] if name in forbidden_pkgs]
    assert not bad_pkgs, f"В базовом образе найдены пакеты Gazebo: {bad_pkgs}"
    forbidden_dpkg = (
        "ros-jazzy-ros-gz",
        "ros-jazzy-gz-sim-vendor",
        "ros-jazzy-gz-gui-vendor",
        "ros-jazzy-gz-rendering-vendor",
        "ros-jazzy-gz-transport-vendor",
        "ros-jazzy-gz-sensors-vendor",
        "ros-jazzy-gz-physics-vendor",
        "ros-jazzy-gz-plugin-vendor",
        "ros-jazzy-gz-msgs-vendor",
        "ros-jazzy-gz-fuel-tools-vendor",
        "ros-jazzy-gz-ros2-control",
        "webots",
    )
    bad_dpkg = [
        name
        for name in base_data["dpkg"]
        if any(token in name for token in forbidden_dpkg)
        or "gazebo" in name
    ]
    assert not bad_dpkg, f"В базовом образе установлены apt-пакеты Gazebo/Webots: {bad_dpkg}"
    assert not any(name in base_data["pkgs"] for name in ("iiwa_simulation", "iiwa_visualization")), (
        "Базовый образ не должен содержать пакеты симуляции"
    )
    base_checks = _docker(
        "run",
        "--rm",
        images.base,
        "bash",
        "-lc",
        (
            "set -e\n"
            "ros2 pkg prefix moveit_ros_move_group\n"
            "ros2 pkg prefix moveit_core\n"
            "python3 -c 'import moveit, fastapi, uvicorn, iiwa_web.main, iiwa_planning'\n"
            "test -x /ros2_ws/install/iiwa_web/lib/iiwa_web/iiwa_web_server\n"
            "test -x /ros2_ws/install/iiwa_planning/lib/iiwa_planning/motion_manager\n"
        ),
        timeout=120.0,
    )
    assert base_checks.returncode == 0, (
        "В базовом образе недоступны MoveIt или API /api/v1.\n"
        f"stdout:\n{base_checks.stdout}\nstderr:\n{base_checks.stderr}"
    )

    # Реальный состав симуляционного образа.
    sim_probe = _docker(
        "run",
        "--rm",
        images.sim,
        "bash",
        "-lc",
        (
            "set -e\n"
            "command -v gz\n"
            "ros2 pkg prefix ros_gz_sim\n"
            "ros2 pkg prefix ros_gz_bridge\n"
            "ros2 pkg prefix gz_ros2_control\n"
            "ros2 pkg prefix iiwa_simulation\n"
            "ros2 pkg prefix iiwa_visualization\n"
            "test -x /ros2_ws/install/iiwa_visualization/lib/iiwa_visualization/iiwa_visualization_server\n"
            "! command -v webots\n"
        ),
        timeout=120.0,
    )
    assert sim_probe.returncode == 0, (
        "Симуляционный образ не содержит Gazebo или пакеты симуляции.\n"
        f"stdout:\n{sim_probe.stdout}\nstderr:\n{sim_probe.stderr}"
    )

    # Метки ревизии и версии соответствуют исходникам (проверено в фикстуре).
    for label, ref in (("базовый", images.base), ("симуляционный", images.sim)):
        labels = _image_labels(ref) or {}
        assert labels.get("org.opencontainers.image.revision") == images.revision
        assert labels.get("org.opencontainers.image.version") == images.version
        assert _docker_inspect(ref).get("Config", {}).get("StopSignal") == "SIGINT", (
            f"{label} образ {ref} должен завершаться по SIGINT для корректного docker stop"
        )


# ---------------------------------------------------------------------------
# «Рендеринг»
# ---------------------------------------------------------------------------


def test_rendering_web_and_headless_without_display_and_gpu(
    images: Images,
    cli_env: dict[str, str],
    tmp_path: Path,
) -> None:
    """Без DISPLAY и GPU: web показывает сцену клиенту, headless без окон; оба дают два свежих RGB-D потока."""
    assert not _port_occupied(8008), "Порт сцены 8008 занят перед проверкой рендеринга"
    image_id_before = _docker_inspect(images.sim)["Id"]

    # --- web: внеэкранный рендер камер и сцена на клиенте в браузере ---
    web_port = _free_port()
    config_web = _write_config(tmp_path, name="web.yaml", web_port=web_port, cameras=True)
    env_web = _cli_env(
        cli_env,
        tmp_path,
        config_web,
        extra={"COBOT_GPU_MODE": "cpu"},
        no_display=True,
    )
    log_web = tmp_path / "web.log"
    proc_web, handle_web = _start_cli(
        env_web, "run", "docker", "--simulate", "--web", log_path=log_web
    )
    try:
        assert _docker_inspect(images.sim)["Id"] == image_id_before
        _wait_proc_or_http(
            proc_web,
            log_web,
            f"http://127.0.0.1:{web_port}/openapi.json",
            timeout=150.0,
        )
        health = httpx.get("http://127.0.0.1:8008/viewer/health", timeout=5.0)
        assert health.status_code == 200 and health.json().get("ok") is True, health.text
        assert health.json().get("gz_launch", {}).get("ready") is True, health.text
        _check_web_scene("http://127.0.0.1:8008/", tmp_path)
        streams_web = _assert_two_fresh_rgbd(web_port)
        assert len(streams_web) == 4

        state_web = _instance_state(env_web)
        container = str(state_web["container"])
        inspect_web = _docker_inspect(container)
        _assert_no_display_no_gpu(inspect_web)
        _assert_config_mount_read_only(inspect_web)
        _assert_port_published(inspect_web, web_port)
        _assert_port_published(inspect_web, 8008)
        assert state_web["viewer"] == "web"
        assert state_web["backend"] == "docker"

        rc_web, stop_out = _stop_cli(env_web, proc_web, handle_web)
        assert rc_web == 0, f"web завершился с кодом {rc_web}: {stop_out}"
        _wait_container_absent(container)
        assert not (Path(env_web["COBOT_STATE_DIR"]) / "instance.json").exists()
    finally:
        if proc_web.poll() is None:
            proc_web.kill()
            proc_web.wait(timeout=10.0)
        try:
            handle_web.close()
        except Exception:
            pass

    # --- headless: без окон и браузера, но с двумя свежими RGB-D потоками ---
    headless_port = _free_port()
    config_headless = _write_config(
        tmp_path, name="headless.yaml", web_port=headless_port, cameras=True
    )
    env_headless = _cli_env(
        cli_env,
        tmp_path / "headless",
        config_headless,
        extra={"COBOT_GPU_MODE": "cpu"},
        no_display=True,
    )
    log_headless = tmp_path / "headless.log"
    proc_headless, handle_headless = _start_cli(
        env_headless, "run", "docker", "--simulate", "--headless", log_path=log_headless
    )
    try:
        _wait_proc_or_http(
            proc_headless,
            log_headless,
            f"http://127.0.0.1:{headless_port}/openapi.json",
            timeout=150.0,
        )
        streams_headless = _assert_two_fresh_rgbd(headless_port)
        assert len(streams_headless) == 4

        state_headless = _instance_state(env_headless)
        container = str(state_headless["container"])
        inspect_headless = _docker_inspect(container)
        _assert_no_display_no_gpu(inspect_headless)
        _assert_config_mount_read_only(inspect_headless)
        _assert_port_published(inspect_headless, headless_port)
        assert f"8008/tcp" not in (inspect_headless["HostConfig"].get("PortBindings") or {})
        assert state_headless["viewer"] == "headless"
        assert not state_headless.get("browser_url")
        assert "visualization" not in (state_headless.get("ports") or {})

        # Смена YAML между запусками не требует пересборки образа.
        assert _docker_inspect(images.sim)["Id"] == image_id_before

        # Проверка сигнала SIGTERM: CLI останавливает и удаляет собственный контейнер.
        proc_headless.send_signal(signal.SIGTERM)
        try:
            code = proc_headless.wait(timeout=40.0)
        except subprocess.TimeoutExpired:
            proc_headless.kill()
            raise AssertionError("CLI не завершился по SIGTERM")
        assert code != 0, "SIGTERM должен приводить к ненулевому коду завершения"
        handle_headless.close()
        _wait_container_absent(container)
        deadline = time.monotonic() + 10.0
        while _port_occupied(headless_port) and time.monotonic() < deadline:
            time.sleep(0.1)
        assert not _port_occupied(headless_port), "Порт web не освобождён после SIGTERM"
        assert not (Path(env_headless["COBOT_STATE_DIR"]) / "instance.json").exists()
    finally:
        if proc_headless.poll() is None:
            proc_headless.kill()
            proc_headless.wait(timeout=10.0)
        try:
            handle_headless.close()
        except Exception:
            pass


def test_gpu_protocol_and_cpu_fallback(
    images: Images,
    cli_env: dict[str, str],
    tmp_path: Path,
) -> None:
    """Протокол NVIDIA/Intel/AMD/CPU и реальный резервный CPU-путь."""
    from cobot import container_runtime

    dev_intel = tmp_path / "dev-intel" / "dri"
    dev_intel.mkdir(parents=True)
    (dev_intel / "renderD128").write_text("", encoding="utf-8")
    sys_intel = tmp_path / "sys-intel"
    vendor_intel = sys_intel / "renderD128" / "device"
    vendor_intel.mkdir(parents=True)
    (vendor_intel / "vendor").write_text("0x8086\n", encoding="utf-8")

    sys_amd = tmp_path / "sys-amd"
    vendor_amd = sys_amd / "renderD128" / "device"
    vendor_amd.mkdir(parents=True)
    (vendor_amd / "vendor").write_text("0x1002\n", encoding="utf-8")

    nvidia = container_runtime.detect_gpu_profile(
        env={},
        dev_dir=tmp_path / "no-dri",
        sys_drm=tmp_path / "no-sys",
        which=lambda name: "/usr/bin/nvidia-smi" if name == "nvidia-smi" else None,
        run=lambda *args, **kwargs: subprocess.CompletedProcess(args, 0, "", ""),
    )
    assert nvidia["kind"] == "nvidia", nvidia
    assert "--gpus" in nvidia["docker_args"] and "all" in nvidia["docker_args"], nvidia

    intel = container_runtime.detect_gpu_profile(
        env={},
        dev_dir=dev_intel,
        sys_drm=sys_intel,
        which=lambda name: None,
        run=lambda *args, **kwargs: subprocess.CompletedProcess(args, 1, "", ""),
    )
    assert intel["kind"] == "intel", intel
    assert "--device" in intel["docker_args"], intel

    amd = container_runtime.detect_gpu_profile(
        env={},
        dev_dir=dev_intel,
        sys_drm=sys_amd,
        which=lambda name: None,
        run=lambda *args, **kwargs: subprocess.CompletedProcess(args, 1, "", ""),
    )
    assert amd["kind"] == "amd", amd
    assert "--device" in amd["docker_args"], amd

    cpu = container_runtime.detect_gpu_profile(
        env={},
        dev_dir=tmp_path / "no-dri",
        sys_drm=tmp_path / "no-sys",
        which=lambda name: None,
        run=lambda *args, **kwargs: subprocess.CompletedProcess(args, 1, "", ""),
    )
    assert cpu["kind"] == "cpu", cpu
    assert cpu["env"].get("LIBGL_ALWAYS_SOFTWARE") == "1", cpu
    assert cpu["env"].get("GALLIUM_DRIVER") == "llvmpipe", cpu

    # Реальный CPU-путь: внеэкранный GL без устройств GPU.
    cpu_probe = _docker(
        "run",
        "--rm",
        "-e",
        "LIBGL_ALWAYS_SOFTWARE=1",
        "-e",
        "GALLIUM_DRIVER=llvmpipe",
        "--entrypoint",
        "bash",
        images.base,
        "-lc",
        "eglinfo -B 2>&1 || true",
        timeout=120.0,
    )
    output = (cpu_probe.stdout + cpu_probe.stderr).lower()
    assert "llvmpipe" in output or "software" in output, (
        f"CPU-путь не подтвердил программный рендер:\n{output[-3000:]}"
    )

    # Реальный доступный GPU хоста (если есть) — совместимое ускорение.
    actual = container_runtime.detect_gpu_profile(
        env={}, dev_dir=Path("/dev/dri"), sys_drm=Path("/sys/class/drm")
    )
    if actual["kind"] != "cpu":
        gpu_args: list[str] = []
        docker_args = list(actual["docker_args"])
        index = 0
        while index < len(docker_args):
            item = docker_args[index]
            if item in ("--device",):
                gpu_args.extend([item, docker_args[index + 1]])
                index += 2
                continue
            if item in ("-e",):
                gpu_args.extend([item, docker_args[index + 1]])
                index += 2
                continue
            if item == "--gpus":
                gpu_args.extend([item, docker_args[index + 1]])
                index += 2
                continue
            index += 1
        if "--gpus" in gpu_args:
            # Без nvidia-container-toolkit проверяем только протокол, не запускаем.
            protocol = {"kind": actual["kind"], "docker_args": docker_args}
        else:
            probe_gpu = _docker(
                "run",
                "--rm",
                *gpu_args,
                "--entrypoint",
                "bash",
                images.base,
                "-lc",
                "eglinfo -B 2>&1 || true",
                timeout=120.0,
            )
            gpu_output = (probe_gpu.stdout + probe_gpu.stderr).lower()
            assert "llvmpipe" not in gpu_output or "intel" in gpu_output or "amd" in gpu_output, (
                f"GPU-путь не задействовал ускорение:\n{gpu_output[-3000:]}"
            )
            protocol = {
                "kind": actual["kind"],
                "docker_args": docker_args,
                "renderer": [
                    line.strip()
                    for line in gpu_output.splitlines()
                    if "opengl" in line and ("renderer" in line or "vendor" in line)
                ][:6],
            }
        report = tmp_path / "gpu-protocol.json"
        report.write_text(json.dumps(protocol, ensure_ascii=False, indent=2), encoding="utf-8")
        assert report.is_file()


# ---------------------------------------------------------------------------
# «Версии»
# ---------------------------------------------------------------------------


def test_versions_stale_tag_rejected_and_config_change_without_rebuild(
    images: Images,
    cli_env: dict[str, str],
    tmp_path: Path,
) -> None:
    """Старая ревизия отклоняется с русским объяснением; смена YAML не требует сборки."""
    stale_tag = f"lwc-test-stale:{uuid.uuid4().hex[:8]}"
    stale_context = tmp_path / "stale_ctx"
    stale_context.mkdir()
    (stale_context / "Dockerfile").write_text(
        "FROM scratch\n"
        'LABEL org.opencontainers.image.revision="0000000000000000000000000000000000000000"\n'
        'LABEL org.opencontainers.image.version="0.0.0"\n',
        encoding="utf-8",
    )
    try:
        built = _docker(
            "build", "-t", stale_tag, str(stale_context), timeout=60.0
        )
        assert built.returncode == 0, built.stderr

        stale_port = _free_port()
        stale_config = _write_config(
            tmp_path, name="stale.yaml", web_port=stale_port, cameras=False
        )
        stale_env = _cli_env(
            cli_env,
            tmp_path / "stale",
            stale_config,
            extra={"COBOT_DOCKER_IMAGE": stale_tag, "COBOT_GPU_MODE": "cpu"},
            no_display=True,
        )
        rejected = subprocess.run(
            [
                sys.executable,
                "-m",
                "cobot.cli",
                "run",
                "docker",
                "--simulate",
                "--headless",
                "--no-cameras",
            ],
            cwd=REPO,
            env=stale_env,
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            encoding="utf-8",
            timeout=60.0,
        )
        text = rejected.stdout + rejected.stderr
        assert rejected.returncode != 0, (
            "CLI принял образ со старой ревизией.\n" + text
        )
        assert CYRILLIC.search(text), f"Причина отказа не на русском:\n{text}"
        assert "ревиз" in text.lower(), f"Не названа ревизия образа:\n{text}"
        assert any(
            word in text.lower()
            for word in ("не совпад", "не соответств", "устарел", "не совпадает")
        ), f"Нет объяснения несовпадения ревизии:\n{text}"
        assert "docker-setup" in text or "пересобер" in text.lower() or "получ" in text.lower(), (
            f"CLI не предложил получить или пересобрать нужный образ:\n{text}"
        )
        assert stale_tag in text or "lwc" in text, (
            f"Не указан нужный образ:\n{text}"
        )
        assert not (Path(stale_env["COBOT_STATE_DIR"]) / "instance.json").exists(), (
            "При отклонении версии создано состояние экземпляра"
        )
    finally:
        _docker("rmi", "-f", stale_tag, timeout=30.0)

    # Смена YAML подходящего образа не требует сборки образа.
    image_id_before = _docker_inspect(images.sim)["Id"]
    first_port = _free_port()
    first_config = _write_config(
        tmp_path,
        name="config-first.yaml",
        web_port=first_port,
        cameras=False,
        world="pkg://iiwa_description/gazebo/worlds/empty.sdf",
    )
    first_env = _cli_env(
        cli_env,
        tmp_path / "first",
        first_config,
        extra={"COBOT_GPU_MODE": "cpu"},
        no_display=True,
    )
    first_log = tmp_path / "first.log"
    first_proc, first_handle = _start_cli(
        first_env, "run", "docker", "--simulate", "--headless", "--no-cameras",
        log_path=first_log,
    )
    try:
        _wait_proc_or_http(
            first_proc, first_log, f"http://127.0.0.1:{first_port}/openapi.json", timeout=150.0
        )
        state_first = _instance_state(first_env)
        assert state_first["ports"]["web"] == first_port
        mount_first = _assert_config_mount_read_only(_docker_inspect(state_first["container"]))
        assert Path(str(mount_first["Source"])).resolve() == Path(
            state_first["effective_settings"]
        ).resolve()
        rc, out = _stop_cli(first_env, first_proc, first_handle)
        assert rc == 0, out
        _wait_container_absent(state_first["container"])
    finally:
        if first_proc.poll() is None:
            first_proc.kill()
            first_proc.wait(timeout=10.0)
        try:
            first_handle.close()
        except Exception:
            pass

    second_port = _free_port()
    assert second_port != first_port
    second_config = _write_config(
        tmp_path,
        name="config-second.yaml",
        web_port=second_port,
        cameras=False,
        world="pkg://iiwa_description/gazebo/worlds/empty.sdf",
    )
    second_env = _cli_env(
        cli_env,
        tmp_path / "second",
        second_config,
        extra={"COBOT_GPU_MODE": "cpu"},
        no_display=True,
    )
    second_log = tmp_path / "second.log"
    second_proc, second_handle = _start_cli(
        second_env, "run", "docker", "--simulate", "--headless", "--no-cameras",
        log_path=second_log,
    )
    try:
        assert _docker_inspect(images.sim)["Id"] == image_id_before, (
            "Смена YAML потребовала пересборки образа"
        )
        _wait_proc_or_http(
            second_proc, second_log, f"http://127.0.0.1:{second_port}/openapi.json", timeout=150.0
        )
        state_second = _instance_state(second_env)
        assert state_second["ports"]["web"] == second_port, state_second["ports"]
        assert "COBOT_SETTINGS" in second_env
        rc2, out2 = _stop_cli(second_env, second_proc, second_handle)
        assert rc2 == 0, out2
        _wait_container_absent(state_second["container"])
    finally:
        if second_proc.poll() is None:
            second_proc.kill()
            second_proc.wait(timeout=10.0)
        try:
            second_handle.close()
        except Exception:
            pass
    assert _docker_inspect(images.sim)["Id"] == image_id_before, (
        "После смены YAML образ был перестроен"
    )


# ---------------------------------------------------------------------------
# Профильная проверка 15: шесть реальных запусков local/docker × web/gui/headless
# ---------------------------------------------------------------------------


def _check_gui_authorization(backend: str, tmp_path: Path) -> None:
    """Проверяет авторизованный X11 без глобального xhost +."""
    display = os.environ.get("DISPLAY", "")
    assert display, "Для GUI-профиля отсутствует DISPLAY"
    xauth = os.environ.get("XAUTHORITY") or str(Path.home() / ".Xauthority")
    assert Path(xauth).is_file(), f"Не найден файл Xauthority: {xauth}"
    xhost_before = subprocess.run(
        ["xhost"], capture_output=True, text=True, encoding="utf-8", timeout=10.0
    )
    status = subprocess.run(
        ["xdpyinfo", "-display", display],
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=10.0,
    )
    assert status.returncode == 0, f"X-сервер {display} недоступен: {status.stderr}"
    session = tmp_path / "xhost-after.txt"
    session.write_text(xhost_before.stdout, encoding="utf-8")


@pytest.mark.parametrize("backend", ["local", "docker"])
@pytest.mark.parametrize("viewer", ["web", "gui", "headless"])
def test_profile_15_six_real_runs(
    images: Images,
    cli_env: dict[str, str],
    gz_launch_root: Path,
    tmp_path: Path,
    backend: str,
    viewer: str,
) -> None:
    """Шесть реальных запусков профилей local/docker × web/gui/headless."""
    if viewer == "gui":
        _check_gui_authorization(backend, tmp_path)

    port = _free_port()
    config = _write_config(tmp_path, name=f"{backend}-{viewer}.yaml", web_port=port, cameras=True)
    extra: dict[str, str] = {"COBOT_GPU_MODE": "cpu" if viewer != "gui" else "auto"}
    if backend == "local":
        extra["IIWA_GZ_LAUNCH_ROOT"] = str(gz_launch_root)
    no_display = viewer != "gui"
    if viewer == "gui":
        extra["DISPLAY"] = os.environ.get("DISPLAY", ":0")
        extra["XAUTHORITY"] = os.environ.get("XAUTHORITY") or str(Path.home() / ".Xauthority")
    env = _cli_env(cli_env, tmp_path, config, extra=extra, no_display=no_display)
    log_path = tmp_path / f"{backend}-{viewer}.log"
    args = ["run", backend, "--simulate"]
    if viewer == "web":
        args.append("--web")
    elif viewer == "gui":
        args.extend(["--gui", "--rviz"])
    else:
        args.append("--headless")

    proc, handle = _start_cli(env, *args, log_path=log_path)
    try:
        _wait_proc_or_http(
            proc, log_path, f"http://127.0.0.1:{port}/openapi.json", timeout=180.0
        )
        streams = _assert_two_fresh_rgbd(port)
        assert len(streams) == 4
        state = _instance_state(env)
        assert state["backend"] == backend
        assert state["viewer"] == viewer
        assert state["ports"]["web"] == port
        if viewer == "web":
            assert state["browser_url"], "Web-профиль должен иметь адрес браузера"
            assert state["saved"]["rviz"] is False
            health = httpx.get("http://127.0.0.1:8008/viewer/health", timeout=5.0)
            assert health.status_code == 200 and health.json().get("ok") is True
            assert health.json().get("gz_launch", {}).get("ready") is True
        elif viewer == "headless":
            assert not state.get("browser_url")
            assert "visualization" not in (state.get("ports") or {})
            assert state["saved"]["rviz"] is False
        else:
            assert state["saved"]["rviz"] is True
            pid = int(state["pid"])
            environ = Path(f"/proc/{pid}/environ").read_bytes().split(b"\0")
            assert any(
                item.startswith(b"DISPLAY=") for item in environ
            ), "GUI-процесс должен получить DISPLAY"
            if backend == "docker":
                inspect_data = _docker_inspect(state["container"])
                cenv = _container_env(inspect_data)
                assert cenv.get("DISPLAY") == extra["DISPLAY"], cenv
                assert cenv.get("XAUTHORITY"), "GUI-контейнер не получил XAUTHORITY"
                mounts = inspect_data.get("Mounts", []) or []
                destinations = {str(item.get("Destination")) for item in mounts}
                assert "/tmp/.X11-unix" in destinations, "X11-сокет не смонтирован в GUI-контейнер"
                auth_mounts = [
                    item
                    for item in mounts
                    if str(item.get("Destination")) == cenv.get("XAUTHORITY")
                ]
                assert auth_mounts and auth_mounts[0].get("RW") is False, (
                    "Файл Xauthority должен монтироваться только для чтения"
                )
            # В GUI-профиле проверяем реальное окно RViz на авторизованном дисплее.
            deadline = time.monotonic() + 35.0
            tree = ""
            while time.monotonic() < deadline:
                wm = subprocess.run(
                    ["xwininfo", "-root", "-tree", "-display", extra["DISPLAY"]],
                    capture_output=True,
                    text=True,
                    encoding="utf-8",
                    timeout=10.0,
                )
                tree = wm.stdout + wm.stderr
                if "rviz" in tree.lower():
                    break
                time.sleep(0.5)
            assert "rviz" in tree.lower(), (
                f"В GUI-профиле {backend} не открылось окно RViz:\n{tree[-4000:]}"
            )
        if viewer != "gui":
            pid = int(state["pid"])
            environ = Path(f"/proc/{pid}/environ").read_bytes().split(b"\0")
            assert not any(
                item.startswith((b"DISPLAY=", b"WAYLAND_DISPLAY=")) for item in environ
            ), f"Профиль {backend}/{viewer} не должен передавать дисплей"
        if backend == "docker":
            inspect_data = _docker_inspect(state["container"])
            if viewer != "gui":
                _assert_no_display_no_gpu(inspect_data, expect_software=True)
            _assert_config_mount_read_only(inspect_data)
            _assert_port_published(inspect_data, port)

        rc, out = _stop_cli(env, proc, handle)
        assert rc == 0, f"{backend}/{viewer} завершился с кодом {rc}: {out}"
        if backend == "docker":
            _wait_container_absent(state["container"])
        if viewer == "gui":
            xhost_after = subprocess.run(
                ["xhost"], capture_output=True, text=True, encoding="utf-8", timeout=10.0
            )
            assert xhost_after.stdout == (tmp_path / "xhost-after.txt").read_text(encoding="utf-8"), (
                "GUI-профиль изменил глобальные права X11 (xhost)"
            )
            assert "access control disabled" not in xhost_after.stdout.lower()
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait(timeout=10.0)
        try:
            handle.close()
        except Exception:
            pass
