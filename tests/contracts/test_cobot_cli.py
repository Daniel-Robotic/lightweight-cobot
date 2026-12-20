"""Контрактные тесты этапа 14: терминальное управление (cobot CLI).

Проверяются три сценария спецификации cobot-cli на реальных изолированных
запусках CLI:
- «Без вопросов»: при закрытом stdin выбирается docker --simulate --headless
  --no-cameras; нет запроса ввода, дисплея, окон, браузера и камер; файл
  настроек остаётся прежним. Отдельно проверяется запуск по умолчанию
  (симуляция local/headless) и headless без отключения камер.
- «Режимы»: конфиг с реальным режимом без явного --real отклоняется до старта
  и без подключения к FRI; взаимоисключающие ключи отклоняются до старта;
  три режима визуализации для local и docker проходят через тестовый адаптер;
  --interactive задаёт все вопросы меню и не меняет файл настроек.
- «Команды»: зарегистрированы все команды; doctor обнаруживает занятый порт и
  отсутствующий компонент (причина и действие на русском, ненулевой код);
  stop сначала запрашивает останов движения и ждёт подтверждения, при отказе
  не сообщает об успехе, очищает только собственные ресурсы и повторный stop
  не затрагивает чужие процессы; status, logs, restart, version и test работают.
"""

from __future__ import annotations

import json
import os
import pty
import re
import select
import signal
import socket
import subprocess
import sys
import termios
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Optional

import pytest
import yaml


REPO = Path(__file__).resolve().parents[2]
CYRILLIC = re.compile(r"[А-Яа-яЁё]")
REQUIRED_COMMANDS = [
    "setup",
    "local-setup",
    "docker-setup",
    "robot-setup",
    "run",
    "gazebo",
    "rviz",
    "stop",
    "restart",
    "status",
    "doctor",
    "rebuild",
    "update",
    "test",
    "logs",
    "clean",
    "version",
]

ADAPTER_CODE = r'''#!/usr/bin/env python3
"""Тестовый адаптер среды local/docker для контрактных проверок CLI.

Запускается вместо настоящего ros2 launch или docker run, сохраняет запрос
CLI, поднимает локальный HTTP API /api/v1/motion/stop и держит дочерний
процесс в той же сессии, чтобы stop проверялся на реальных сигналах и портах.
"""
import json
import os
import signal
import subprocess
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

request_path = Path(sys.argv[1])
req = json.loads(request_path.read_text(encoding="utf-8"))
record_path = Path(os.environ["ADAPTER_RECORD"])

child = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(600)"])
record = {
    "request": req,
    "argv": sys.argv,
    "pid": os.getpid(),
    "pgid": os.getpgrp(),
    "sid": os.getsid(0),
    "child_pid": child.pid,
    "cwd": os.getcwd(),
    "env": {
        key: os.environ.get(key)
        for key in ("DISPLAY", "WAYLAND_DISPLAY", "COBOT_INSTANCE_ID")
    },
}

stop_confirmed = os.environ.get("ADAPTER_STOP_REFUSE") != "1"
stop_log = os.environ.get("ADAPTER_STOP_LOG")
server = None

if req.get("web", {}).get("enabled"):
    port = int(req["web"]["port"])

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            return

        def _json(self, code, payload):
            body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_POST(self):
            if self.path.startswith("/api/v1/motion/stop"):
                length = int(self.headers.get("Content-Length", "0") or 0)
                body = self.rfile.read(length).decode("utf-8") if length else ""
                if stop_log:
                    with open(stop_log, "a", encoding="utf-8") as fh:
                        fh.write(json.dumps({"path": self.path, "body": body}, ensure_ascii=False) + "\n")
                if stop_confirmed:
                    self._json(200, {
                        "success": True,
                        "stop_confirmed": True,
                        "state": "IDLE",
                        "message": "Останов подтверждён",
                    })
                else:
                    self._json(200, {
                        "success": False,
                        "stop_confirmed": False,
                        "state": "STOPPING",
                        "message": "Останов не подтверждён",
                    })
            else:
                self._json(404, {"detail": "not found"})

        def do_GET(self):
            if self.path.startswith("/api/v1/motion/stop/status"):
                self._json(200, {
                    "success": True,
                    "stop_confirmed": stop_confirmed,
                    "state": "IDLE" if stop_confirmed else "STOPPING",
                    "message": "Состояние останова",
                })
            else:
                self._json(404, {"detail": "not found"})

    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    record["api_port"] = port

record_path.write_text(json.dumps(record, ensure_ascii=False), encoding="utf-8")
ready_path = os.environ.get("ADAPTER_READY")
if ready_path:
    Path(ready_path).write_text(str(os.getpid()), encoding="utf-8")

print(
    "адаптер запущен: backend=%s mode=%s viewer=%s"
    % (req.get("backend"), req.get("mode"), req.get("viewer")),
    flush=True,
)

stop_event = threading.Event()


def _on_signal(signum, frame):
    stop_event.set()


signal.signal(signal.SIGTERM, _on_signal)
signal.signal(signal.SIGINT, _on_signal)
while not stop_event.wait(0.1):
    pass

if server is not None:
    try:
        server.shutdown()
    except Exception:
        pass
try:
    child.terminate()
except Exception:
    pass
sys.exit(0)
'''


@dataclass
class CliContext:
    """Изолированное окружение CLI с установленным ROS 2 workspace."""

    base_env: dict[str, str]
    install: Path


def _build_install(tmp_path_factory: pytest.TempPathFactory) -> Path:
    """Возвращает штатный install репозитория, собирая его при отсутствии."""
    install = REPO / "install"
    if (install / "setup.bash").is_file():
        return install
    root = tmp_path_factory.mktemp("cobot_cli_ws")
    env = os.environ.copy()
    for key in list(env):
        if key.startswith(("AMENT_PREFIX_PATH", "COLCON_PREFIX_PATH", "PYTHONPATH", "LD_LIBRARY_PATH")):
            env.pop(key, None)
    env["COLCON_DEFAULTS_FILE"] = str(REPO / "colcon_defaults.yaml")
    command = (
        "set -e\n"
        "source /opt/ros/jazzy/setup.bash\n"
        f"colcon --log-base '{root / 'log'}' build "
        "--packages-select iiwa_msgs iiwa_config iiwa_description iiwa_utils "
        f"--build-base '{root / 'build'}' --install-base '{root / 'install'}' "
        "--mixin release --event-handlers console_direct-"
    )
    result = subprocess.run(
        ["/bin/bash", "--noprofile", "--norc", "-c", command],
        cwd=REPO,
        env=env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=600,
    )
    if result.returncode != 0:
        raise AssertionError(
            "Не удалось собрать временный префикс для тестов CLI.\n"
            f"stdout:\n{result.stdout}\nstderr:\n{result.stderr}"
        )
    return root / "install"


@pytest.fixture(scope="session")
def cli_ctx(tmp_path_factory: pytest.TempPathFactory) -> CliContext:
    """Готовит окружение после source ROS 2 и установленного workspace."""
    install = _build_install(tmp_path_factory)
    script = (
        "set -e\n"
        "source /opt/ros/jazzy/setup.bash\n"
        f"source '{install}/setup.bash'\n"
        f"'{sys.executable}' -c 'import json, os; print(json.dumps(dict(os.environ)))'\n"
    )
    result = subprocess.run(
        ["/bin/bash", "--noprofile", "--norc", "-c", script],
        cwd=REPO,
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=60,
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
    return CliContext(base_env=env, install=install)


def _free_port() -> int:
    """Возвращает свободный локальный TCP-порт."""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return int(sock.getsockname()[1])


def _port_occupied(port: int) -> bool:
    """Проверяет, занят ли порт на 127.0.0.1."""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.settimeout(0.2)
        return sock.connect_ex(("127.0.0.1", port)) == 0


def _write_config(tmp_path: Path, **options: Any) -> Path:
    """Создаёт временный корневой конфиг с заданными runtime/ports/камерами."""
    data = yaml.safe_load((REPO / "cobot-setting.yaml").read_text(encoding="utf-8"))
    data["runtime"].update(options.get("runtime", {}))
    data["web"]["enabled"] = bool(options.get("web_enabled", True))
    data["web"]["port"] = int(options.get("web_port", _free_port()))
    data["web"]["host"] = "127.0.0.1"
    data["foxglove"]["enabled"] = bool(options.get("foxglove_enabled", False))
    data["foxglove"]["port"] = int(options.get("foxglove_port", _free_port()))
    if "cameras_enabled" in options:
        enabled = bool(options["cameras_enabled"])
        for camera in data["digital_twin"]["gazebo"]["cameras"]:
            camera["enabled"] = enabled
    if "world" in options:
        data["digital_twin"]["gazebo"]["world"] = options["world"]
    path = tmp_path / "cobot-setting.test.yaml"
    path.write_text(yaml.safe_dump(data, allow_unicode=True, sort_keys=False), encoding="utf-8")
    return path


def _write_adapter(tmp_path: Path) -> Path:
    """Создаёт исполняемый тестовый адаптер local/docker."""
    path = tmp_path / "cobot_adapter.py"
    path.write_text(ADAPTER_CODE, encoding="utf-8")
    path.chmod(0o755)
    return path


def _env(
    ctx: CliContext,
    tmp_path: Path,
    config: Path,
    adapter: Optional[Path] = None,
    extra: Optional[dict[str, str]] = None,
    record: Optional[Path] = None,
    ready: Optional[Path] = None,
) -> dict[str, str]:
    """Собирает изолированное окружение одного запуска CLI."""
    env = dict(ctx.base_env)
    state_dir = tmp_path / "state"
    env["COBOT_STATE_DIR"] = str(state_dir)
    env["COBOT_SETTINGS"] = str(config)
    if adapter is not None:
        env["COBOT_LAUNCH_ADAPTER"] = str(adapter)
        env["ADAPTER_RECORD"] = str(record or (tmp_path / "adapter-record.json"))
        env["ADAPTER_READY"] = str(ready or (tmp_path / "adapter-ready"))
    if extra:
        env.update(extra)
    return env


def _cli_cmd(*args: str) -> list[str]:
    """Команда запуска CLI без установленного console script."""
    return [sys.executable, "-m", "cobot.cli", *args]


def _run_cli(
    env: dict[str, str],
    *args: str,
    timeout: float = 30.0,
    stdin: Any = subprocess.DEVNULL,
) -> subprocess.CompletedProcess[str]:
    """Запускает CLI синхронно и возвращает вывод."""
    return subprocess.run(
        _cli_cmd(*args),
        cwd=str(REPO),
        env=env,
        stdin=stdin,
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=timeout,
    )


def _start_cli(
    env: dict[str, str],
    *args: str,
    stdin: Any = subprocess.DEVNULL,
    stdout: Any = subprocess.PIPE,
) -> subprocess.Popen[str]:
    """Запускает CLI в фоне."""
    return subprocess.Popen(
        _cli_cmd(*args),
        cwd=str(REPO),
        env=env,
        stdin=stdin,
        stdout=stdout,
        stderr=subprocess.STDOUT,
        text=True,
        encoding="utf-8",
    )


def _wait_file(path: Path, timeout: float = 12.0) -> str:
    """Ждёт появления файла готовности адаптера."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if path.is_file() and path.read_text(encoding="utf-8").strip():
            return path.read_text(encoding="utf-8").strip()
        time.sleep(0.05)
    raise AssertionError(f"Файл готовности не появился за {timeout} с: {path}")


def _finish(proc: subprocess.Popen[str], timeout: float = 15.0) -> tuple[int, str]:
    """Дожидается завершения фонового CLI и возвращает код и вывод."""
    try:
        out, _ = proc.communicate(timeout=timeout)
    except subprocess.TimeoutExpired:
        proc.kill()
        out, _ = proc.communicate()
        raise AssertionError(f"CLI не завершился за {timeout} с.\nВывод:\n{out}")
    return proc.returncode, out or ""


def _wait_exit_or_kill(proc: subprocess.Popen[str], timeout: float = 3.0) -> None:
    """Даёт CLI завершиться после stop, иначе принудительно завершает."""
    if proc.poll() is not None:
        return
    try:
        proc.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        proc.kill()


def _wait_dead(pid: int, timeout: float = 8.0) -> None:
    """Ждёт исчезновения процесса из таблицы процессов."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            os.kill(pid, 0)
        except ProcessLookupError:
            return
        except PermissionError:
            pass
        stat_path = Path(f"/proc/{pid}/stat")
        if stat_path.exists():
            try:
                state = stat_path.read_text(encoding="utf-8").rsplit(")", 1)[1].split()[0]
                if state == "Z":
                    return
            except Exception:
                return
        time.sleep(0.05)
    raise AssertionError(f"Процесс {pid} остался жив после останова")


def _wait_api(port: int, timeout: float = 8.0) -> None:
    """Ждёт открытия HTTP API адаптера."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if _port_occupied(port):
            return
        time.sleep(0.05)
    raise AssertionError(f"HTTP API адаптера не открыл порт {port}")


def _read_record(path: Path) -> dict[str, Any]:
    """Читает запись тестового адаптера."""
    assert path.is_file(), f"Тестовый адаптер не был запущен: {path}"
    return json.loads(path.read_text(encoding="utf-8"))


def _start_instance(
    ctx: CliContext,
    tmp_path: Path,
    config: Path,
    adapter: Path,
    *args: str,
    extra: Optional[dict[str, str]] = None,
    record_name: str = "adapter-record.json",
    ready_name: str = "adapter-ready",
) -> tuple[subprocess.Popen[str], Path, Path, dict[str, str]]:
    """Запускает экземпляр через адаптер и дожидается его готовности."""
    record = tmp_path / record_name
    ready = tmp_path / ready_name
    for path in (record, ready):
        if path.exists():
            path.unlink()
    env = _env(ctx, tmp_path, config, adapter, extra=extra, record=record, ready=ready)
    proc = _start_cli(env, "run", *args)
    pid_text = _wait_file(ready)
    assert int(pid_text) > 0
    return proc, record, ready, env


# ---------------------------------------------------------------------------
# «Без вопросов»
# ---------------------------------------------------------------------------


def test_no_questions_closed_stdin_docker_headless_no_cameras(
    cli_ctx: CliContext, tmp_path: Path
) -> None:
    """Закрытый stdin, docker --simulate --headless --no-cameras — без вопросов."""
    adapter = _write_adapter(tmp_path)
    config = _write_config(tmp_path, cameras_enabled=True)
    before = config.read_bytes()
    record = tmp_path / "adapter-record.json"
    ready = tmp_path / "adapter-ready"
    env = _env(
        cli_ctx,
        tmp_path,
        config,
        adapter,
        record=record,
        ready=ready,
        extra={"DISPLAY": ":99", "WAYLAND_DISPLAY": "wayland-9"},
    )
    proc = _start_cli(env, "run", "docker", "--simulate", "--headless", "--no-cameras")
    try:
        _wait_file(ready)
        data = _read_record(record)
        req = data["request"]

        assert req["backend"] == "docker"
        assert req["mode"] == "simulation"
        assert req["viewer"] == "headless"
        assert req["cameras"] == [], "Камеры должны быть отключены ключом --no-cameras"
        assert req["rviz"] is False, "Headless не должен запускать окна RViz"
        assert not {"visualization", "browser"} & req.keys()
        assert req["effective_settings"]["runtime"]["viewer"] == "headless"
        assert req["effective_settings"]["runtime"]["backend"] == "docker"
        assert req["effective_settings"]["runtime"]["mode"] == "simulation"
        assert req["effective_settings"]["digital_twin"]["gazebo"]["cameras"] == []
        assert data["env"]["DISPLAY"] is None, "Headless не должен передавать DISPLAY"
        assert data["env"]["WAYLAND_DISPLAY"] is None, (
            "Headless не должен передавать WAYLAND_DISPLAY"
        )

        stop = _run_cli(env, "stop")
        assert stop.returncode == 0, f"stop завершился с ошибкой:\n{stop.stdout}\n{stop.stderr}"
    finally:
        if proc.poll() is None:
            _run_cli(env, "stop", timeout=15.0)
            try:
                proc.wait(timeout=8.0)
            except subprocess.TimeoutExpired:
                proc.kill()
        run_rc, run_out = _finish(proc)
        assert run_rc == 0, f"run завершился с кодом {run_rc}:\n{run_out}"
        assert "Как запустить" not in run_out and "Что запустить" not in run_out, (
            f"CLI задал вопрос при закрытом stdin:\n{run_out}"
        )
        assert config.read_bytes() == before, "Файл настроек изменился при запуске"


def test_no_questions_default_is_local_headless_and_headless_keeps_cameras(
    cli_ctx: CliContext, tmp_path: Path
) -> None:
    """По умолчанию симуляция local/headless; headless не отключает камеры сам."""
    adapter = _write_adapter(tmp_path)
    config = _write_config(tmp_path, cameras_enabled=True)
    before = config.read_bytes()

    # Запуск без аргументов и с закрытым stdin: значения из конфига, не меню.
    record = tmp_path / "default-record.json"
    ready = tmp_path / "default-ready"
    env = _env(
        cli_ctx,
        tmp_path,
        config,
        adapter,
        record=record,
        ready=ready,
        extra={"DISPLAY": ":99"},
    )
    proc = _start_cli(env, "run")
    try:
        _wait_file(ready)
        req = _read_record(record)["request"]
        assert req["backend"] == "local"
        assert req["mode"] == "simulation"
        assert req["viewer"] == "headless"
        assert len(req["cameras"]) == 2, "По умолчанию обе камеры включены"
        assert not {"visualization", "browser"} & req.keys()
        assert "visualization" not in req["effective_settings"]
        stop = _run_cli(env, "stop")
        assert stop.returncode == 0, stop.stdout + stop.stderr
    finally:
        _wait_exit_or_kill(proc)
        run_rc, run_out = _finish(proc)
        assert run_rc == 0, f"run завершился с кодом {run_rc}:\n{run_out}"
        assert "Как запустить" not in run_out and "Что запустить" not in run_out
        assert config.read_bytes() == before

    # Headless подавляет окна и браузер, но оставляет камеры включёнными.
    record2 = tmp_path / "headless-record.json"
    ready2 = tmp_path / "headless-ready"
    env2 = _env(
        cli_ctx,
        tmp_path,
        config,
        adapter,
        record=record2,
        ready=ready2,
        extra={"DISPLAY": ":99", "WAYLAND_DISPLAY": "wayland-9"},
    )
    proc2 = _start_cli(env2, "run", "--simulate", "--headless")
    try:
        _wait_file(ready2)
        data2 = _read_record(record2)
        req2 = data2["request"]
        assert req2["viewer"] == "headless"
        assert len(req2["cameras"]) == 2, "Headless не отключает камеры"
        assert req2["rviz"] is False
        assert not {"visualization", "browser"} & req2.keys()
        assert data2["env"]["DISPLAY"] is None
        assert data2["env"]["WAYLAND_DISPLAY"] is None
        stop2 = _run_cli(env2, "stop")
        assert stop2.returncode == 0, stop2.stdout + stop2.stderr
    finally:
        _wait_exit_or_kill(proc2)
        run_rc2, run_out2 = _finish(proc2)
        assert run_rc2 == 0, f"run завершился с кодом {run_rc2}:\n{run_out2}"
        assert config.read_bytes() == before


# ---------------------------------------------------------------------------
# «Режимы»
# ---------------------------------------------------------------------------


def test_modes_real_config_requires_explicit_confirmation_and_conflicts_rejected(
    cli_ctx: CliContext, tmp_path: Path
) -> None:
    """Реальный режим из конфига без --real не запускает FRI; конфликты отклонены."""
    adapter = _write_adapter(tmp_path)
    real_config = _write_config(tmp_path, runtime={"mode": "real", "backend": "local"})
    record = tmp_path / "real-record.json"
    ready = tmp_path / "real-ready"
    env = _env(
        cli_ctx,
        tmp_path,
        real_config,
        adapter,
        record=record,
        ready=ready,
    )

    rejected = _run_cli(env, "run", "local")
    assert rejected.returncode != 0, "Реальный режим из конфига не был отклонён"
    text = rejected.stdout + rejected.stderr
    assert CYRILLIC.search(text), f"Причина отказа не на русском:\n{text}"
    assert "реальн" in text.lower(), f"Нет причины о реальном режиме:\n{text}"
    assert "подтверд" in text.lower() or "--real" in text, (
        f"Нет указания на явное подтверждение --real:\n{text}"
    )
    assert not record.exists(), "Адаптер/FRI был запущен без явного подтверждения"
    assert not ready.exists(), "До старта реального режима не должно быть запуска"

    # Конфликтующие ключи отклоняются до старта.
    conflict1 = _run_cli(env, "run", "--simulate", "--real")
    assert conflict1.returncode != 0
    text1 = conflict1.stdout + conflict1.stderr
    assert CYRILLIC.search(text1)
    assert "взаимоисключ" in text1.lower(), f"Нет русской причины конфликта:\n{text1}"
    assert not record.exists()

    conflict2 = _run_cli(env, "run", "--simulate", "--gui", "--headless")
    assert conflict2.returncode != 0
    text2 = conflict2.stdout + conflict2.stderr
    assert CYRILLIC.search(text2)
    assert "несовмест" in text2.lower(), f"Нет русской причины конфликта:\n{text2}"
    assert not record.exists()

    # Явный --real в текущем вызове разрешает запуск реального режима.
    proc = _start_cli(env, "run", "local", "--real")
    try:
        _wait_file(ready)
        data = _read_record(record)
        assert data["request"]["mode"] == "real"
        assert data["request"]["backend"] == "local"
        assert data["request"]["real_confirmed"] is True
        stop = _run_cli(env, "stop")
        assert stop.returncode == 0, stop.stdout + stop.stderr
    finally:
        _wait_exit_or_kill(proc)
        run_rc, run_out = _finish(proc)
        assert run_rc == 0, f"run завершился с кодом {run_rc}:\n{run_out}"


@pytest.mark.parametrize("backend", ["local", "docker"])
@pytest.mark.parametrize("viewer", ["gui", "rviz", "both", "headless"])
@pytest.mark.parametrize("api", [True, False])
def test_modes_four_viewers_for_two_backends_via_adapter(
    cli_ctx: CliContext, tmp_path: Path, backend: str, viewer: str, api: bool
) -> None:
    """Четыре режима визуализации для local и docker проходят через адаптер."""
    adapter = _write_adapter(tmp_path)
    config = _write_config(tmp_path, cameras_enabled=True)
    before = config.read_bytes()
    tag = f"{backend}-{viewer}"
    record = tmp_path / f"{tag}-record.json"
    ready = tmp_path / f"{tag}-ready"
    extra = {"DISPLAY": ":99", "WAYLAND_DISPLAY": "wayland-9"}
    env = _env(
        cli_ctx,
        tmp_path,
        config,
        adapter,
        extra=extra,
        record=record,
        ready=ready,
    )
    args = ["run", backend, "--simulate"]
    args.extend(["--gui", "--rviz"] if viewer == "both" else ["--" + viewer])
    if not api:
        args.append("--no-api")

    proc = _start_cli(env, *args)
    try:
        _wait_file(ready)
        data = _read_record(record)
        req = data["request"]
        assert req["backend"] == backend
        assert req["mode"] == "simulation"
        assert req["viewer"] == ("gui" if viewer in ("gui", "both") else "headless")
        assert len(req["cameras"]) == 2, f"{tag}: камеры не должны отключаться автоматически"
        assert not {"visualization", "browser"} & req.keys()
        assert req["rviz"] is (viewer in ("rviz", "both"))
        assert req["web"]["enabled"] is api
        assert data["env"]["DISPLAY"] is None
        assert data["env"]["WAYLAND_DISPLAY"] is None
        stop = _run_cli(env, "stop")
        assert stop.returncode == 0, stop.stdout + stop.stderr
    finally:
        _wait_exit_or_kill(proc)
        run_rc, run_out = _finish(proc)
        assert run_rc == 0, f"{tag}: run завершился с кодом {run_rc}:\n{run_out}"
        assert config.read_bytes() == before, f"{tag}: файл настроек изменился"


def test_modes_interactive_menu_asks_all_questions_and_keeps_config(
    cli_ctx: CliContext, tmp_path: Path
) -> None:
    """--interactive спрашивает среду, режим, визуализацию, API, камеры, RViz, Foxglove."""
    adapter = _write_adapter(tmp_path)
    config = _write_config(tmp_path, foxglove_enabled=False, cameras_enabled=True)
    before = config.read_bytes()
    record = tmp_path / "interactive-record.json"
    ready = tmp_path / "interactive-ready"
    env = _env(
        cli_ctx,
        tmp_path,
        config,
        adapter,
        record=record,
        ready=ready,
    )

    master, slave = pty.openpty()
    proc = subprocess.Popen(
        _cli_cmd("run", "--interactive"),
        cwd=str(REPO),
        env=env,
        stdin=slave,
        stdout=slave,
        stderr=slave,
        close_fds=True,
    )
    os.close(slave)
    chunks: list[str] = []

    def _reader() -> None:
        while True:
            try:
                ready_fds, _, _ = select.select([master], [], [], 0.2)
                if not ready_fds:
                    if proc.poll() is not None:
                        break
                    continue
                data = os.read(master, 4096)
                if not data:
                    break
                chunks.append(data.decode("utf-8", errors="replace"))
            except OSError:
                break

    thread = threading.Thread(target=_reader, daemon=True)
    thread.start()
    try:
        # Семь значений по умолчанию: среда, режим, визуализация, API,
        # обе камеры, RViz, Foxglove.
        # tty.setraw сбрасывает ранний ввод: ждём вопроса и готовности терминала.
        deadline = time.monotonic() + 15.0
        for prompt in ("Среда", "Режим", "Включить Gazebo", "API", "камер", "Включить RViz", "Foxglove"):
            while prompt not in "".join(chunks) or termios.tcgetattr(master)[3] & termios.ICANON:
                assert proc.poll() is None and time.monotonic() < deadline, (
                    f"Не дождались вопроса {prompt!r}:\n{''.join(chunks)[-1200:]}"
                )
                time.sleep(0.02)
            os.write(master, b"\r")
        _wait_file(ready, timeout=15.0)
        data = _read_record(record)
        req = data["request"]
        assert req["backend"] == "local"
        assert req["mode"] == "simulation"
        assert req["viewer"] == "headless"
        assert req["web"]["enabled"] is True
        assert len(req["cameras"]) == 2
        assert req["rviz"] is False
        assert req["foxglove"]["enabled"] is False
        stop = _run_cli(env, "stop")
        assert stop.returncode == 0, stop.stdout + stop.stderr
    finally:
        _wait_exit_or_kill(proc)
        proc.wait(timeout=8.0)
        try:
            os.close(master)
        except OSError:
            pass
        thread.join(timeout=2.0)
    output = "".join(chunks)
    for fragment in ("Среда", "Режим", "Включить Gazebo", "API", "камер", "RViz", "Foxglove"):
        assert fragment in output, f"В меню --interactive нет вопроса про {fragment!r}:\n{output}"
    assert config.read_bytes() == before, "Интерактивный запуск изменил файл настроек"


def test_modes_missing_display_rejected_before_start(
    cli_ctx: CliContext, tmp_path: Path
) -> None:
    """Явные окна без DISPLAY/WAYLAND_DISPLAY отклоняются до запуска сервера."""
    adapter = _write_adapter(tmp_path)
    config = _write_config(tmp_path, foxglove_enabled=False)
    record = tmp_path / "display-record.json"
    ready = tmp_path / "display-ready"
    env = _env(cli_ctx, tmp_path, config, adapter, record=record, ready=ready)
    env.pop("DISPLAY", None)
    env.pop("WAYLAND_DISPLAY", None)
    for flag in ("--gui", "--rviz"):
        result = _run_cli(env, "run", "local", "--simulate", flag, timeout=20.0)
        assert result.returncode != 0, f"{flag} без дисплея должен быть отклонён"
        text = result.stdout + result.stderr
        assert CYRILLIC.search(text), f"Нет русской причины отказа:\n{text}"
        assert "дисплей" in text.lower(), f"Нет подсказки о дисплее:\n{text}"
        assert "--headless" in text, f"Нет подсказки про --headless:\n{text}"
        assert not record.exists() and not ready.exists(), (
            f"{flag} без дисплея не должен запускать сервер"
        )
    headless = _start_cli(env, "run", "local", "--simulate", "--headless")
    try:
        _wait_file(ready, timeout=15.0)
        req = _read_record(record)["request"]
        assert req["viewer"] == "headless" and req["rviz"] is False
        stop = _run_cli(env, "stop")
        assert stop.returncode == 0, stop.stdout + stop.stderr
    finally:
        if headless.poll() is None:
            headless.kill()
        rc, out = _finish(headless)
        assert rc == 0, out


# ---------------------------------------------------------------------------
# «Команды»
# ---------------------------------------------------------------------------


def test_commands_registered_and_basic_service_commands_work(
    cli_ctx: CliContext, tmp_path: Path
) -> None:
    """Все обязательные команды зарегистрированы; version и test работают."""
    config = _write_config(tmp_path, foxglove_enabled=False)
    env = _env(cli_ctx, tmp_path, config)

    root_help = _run_cli(env, "--help")
    assert root_help.returncode == 0, root_help.stdout + root_help.stderr
    for command in REQUIRED_COMMANDS:
        assert command in root_help.stdout, f"Команда {command} отсутствует в --help"
        cmd_help = _run_cli(env, command, "--help")
        assert cmd_help.returncode == 0, (
            f"Команда {command} не зарегистрирована:\n{cmd_help.stdout}\n{cmd_help.stderr}"
        )
        assert command in (cmd_help.stdout + cmd_help.stderr)

    version = _run_cli(env, "version")
    assert version.returncode == 0, version.stdout + version.stderr
    assert re.search(r"\d+\.\d+", version.stdout), f"Нет версии в выводе:\n{version.stdout}"

    sample = tmp_path / "test_sample_marker.py"
    marker = tmp_path / "sample.ran"
    sample.write_text(
        "from pathlib import Path\n"
        "def test_marker():\n"
        f"    Path({str(marker)!r}).write_text('ok', encoding='utf-8')\n",
        encoding="utf-8",
    )
    tested = _run_cli(env, "test", str(sample), timeout=60.0)
    assert tested.returncode == 0, tested.stdout + tested.stderr
    assert marker.is_file() and marker.read_text(encoding="utf-8") == "ok", (
        "Команда cobot test не выполнила переданный тест"
    )


def test_help_works_without_activated_workspace(
    cli_ctx: CliContext, tmp_path: Path
) -> None:
    """Справка cobot работает без source install/setup.bash и PYTHONPATH workspace."""
    config = _write_config(tmp_path, foxglove_enabled=False)
    env = _env(cli_ctx, tmp_path, config)
    install_root = str(cli_ctx.install)
    env["PYTHONPATH"] = os.pathsep.join(
        entry
        for entry in env.get("PYTHONPATH", "").split(os.pathsep)
        if entry and install_root not in entry
    )
    result = _run_cli(env, "-h")
    assert result.returncode == 0, result.stdout + result.stderr
    assert "Traceback" not in (result.stdout + result.stderr)
    for command in REQUIRED_COMMANDS:
        assert command in result.stdout, f"Команда {command} отсутствует в --help"


def test_doctor_resolves_settings_without_activated_workspace(
    cli_ctx: CliContext, tmp_path: Path
) -> None:
    """doctor находит пакеты pkg:// в install проекта без source install/setup.bash."""
    config = _write_config(tmp_path, foxglove_enabled=False)
    env = _env(cli_ctx, tmp_path, config)
    install_root = str(cli_ctx.install)
    for var in ("PYTHONPATH", "AMENT_PREFIX_PATH", "COLCON_PREFIX_PATH"):
        env[var] = os.pathsep.join(
            entry
            for entry in env.get(var, "").split(os.pathsep)
            if entry and install_root not in entry
        )
    env["COBOT_WORKSPACE_INSTALL"] = install_root
    result = _run_cli(env, "doctor", "--settings", str(config))
    assert result.returncode == 0, result.stdout + result.stderr
    assert "Пакет 'iiwa_config'" not in (result.stdout + result.stderr)


def test_commands_doctor_detects_busy_port_and_missing_component(
    cli_ctx: CliContext, tmp_path: Path
) -> None:
    """doctor: занятый порт и отсутствующий компонент — причина, действие, код != 0."""
    ok_config = _write_config(tmp_path, foxglove_enabled=False)
    env_ok = _env(cli_ctx, tmp_path, ok_config)
    healthy = _run_cli(env_ok, "doctor", timeout=30.0)
    assert healthy.returncode == 0, (
        "doctor не прошёл на исправном окружении:\n"
        f"{healthy.stdout}\n{healthy.stderr}"
    )

    busy_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    busy_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    busy_socket.bind(("0.0.0.0", 0))
    busy_socket.listen(1)
    busy_port = int(busy_socket.getsockname()[1])
    try:
        busy_config = _write_config(tmp_path, web_port=busy_port)
        env_busy = _env(cli_ctx, tmp_path, busy_config)
        busy = _run_cli(env_busy, "doctor", timeout=30.0)
        assert busy.returncode != 0, "doctor не обнаружил занятый порт"
        text = busy.stdout + busy.stderr
        assert CYRILLIC.search(text), f"Диагностика не на русском:\n{text}"
        assert "Причина:" in text and "Действие:" in text, (
            f"Нет причины и действия в выводе doctor:\n{text}"
        )
        assert str(busy_port) in text, f"Не указан занятый порт {busy_port}:\n{text}"
        assert "занят" in text.lower(), f"Нет причины о занятом порте:\n{text}"
    finally:
        busy_socket.close()

    empty_path = tmp_path / "empty-path"
    empty_path.mkdir()
    missing_env = _env(cli_ctx, tmp_path, ok_config, extra={"PATH": str(empty_path)})
    missing = _run_cli(missing_env, "doctor", timeout=30.0)
    assert missing.returncode != 0, "doctor не обнаружил отсутствующий компонент"
    text_missing = missing.stdout + missing.stderr
    assert CYRILLIC.search(text_missing)
    assert "Причина:" in text_missing and "Действие:" in text_missing, (
        f"Нет причины и действия при отсутствующем компоненте:\n{text_missing}"
    )
    assert any(word in text_missing for word in ("Gazebo", "gz", "ROS", "ros2", "colcon")), (
        f"Не назван отсутствующий компонент:\n{text_missing}"
    )


def test_commands_stop_waits_motion_confirmation_and_cleans_only_own_resources(
    cli_ctx: CliContext, tmp_path: Path
) -> None:
    """stop: подтверждение движения, очистка своих процессов/портов, чужое не трогает."""
    adapter = _write_adapter(tmp_path)
    port = _free_port()
    config = _write_config(tmp_path, web_port=port)
    stop_log = tmp_path / "motion-stop.jsonl"
    proc, record_path, _ready, env = _start_instance(
        cli_ctx,
        tmp_path,
        config,
        adapter,
        "docker",
        "--simulate",
        "--headless",
        extra={"ADAPTER_STOP_LOG": str(stop_log)},
    )
    record = _read_record(record_path)
    _wait_api(port)
    assert record["request"]["web"]["enabled"] is True
    state_file = Path(env["COBOT_STATE_DIR"]) / "instance.json"

    # Сначала проверяется status до остановки.
    status = _run_cli(env, "status", "--json")
    assert status.returncode == 0, status.stdout + status.stderr
    status_data = json.loads(status.stdout)
    assert status_data["running"] is True
    assert status_data["pid"] == record["pid"]
    assert status_data["backend"] == "docker"
    assert status_data["ports"]["web"] == port
    assert "browser_url" not in status_data
    assert not any(w["open"] for w in status_data["windows"].values())

    # Журнал экземпляра доступен до и после остановки.
    logs_before = _run_cli(env, "logs")
    assert logs_before.returncode == 0, logs_before.stdout + logs_before.stderr

    stopped = _run_cli(env, "stop", timeout=30.0)
    assert stopped.returncode == 0, stopped.stdout + stopped.stderr
    stop_text = stopped.stdout + stopped.stderr
    assert CYRILLIC.search(stop_text)
    assert stop_log.is_file(), "stop не запросил останов активного движения"
    requests = [
        json.loads(line)
        for line in stop_log.read_text(encoding="utf-8").splitlines()
        if line.strip()
    ]
    assert any("/api/v1/motion/stop" in item["path"] for item in requests), requests

    run_rc, run_out = _finish(proc)
    assert run_rc == 0, f"run завершился с кодом {run_rc}:\n{run_out}"
    _wait_dead(record["pid"])
    _wait_dead(record["child_pid"])
    assert not state_file.exists(), "Файл состояния экземпляра не удалён"
    deadline = time.monotonic() + 5.0
    while _port_occupied(port) and time.monotonic() < deadline:
        time.sleep(0.05)
    assert not _port_occupied(port), f"Порт {port} не освобождён после stop"

    # Повторный stop не трогает чужие процессы.
    foreign = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(60)"])
    try:
        repeated = _run_cli(env, "stop", timeout=15.0)
        assert repeated.returncode == 0, repeated.stdout + repeated.stderr
        assert foreign.poll() is None, "Повторный stop затронул чужой процесс"
        status_after = _run_cli(env, "status", "--json")
        assert status_after.returncode == 0
        assert json.loads(status_after.stdout)["running"] is False
    finally:
        foreign.terminate()
        try:
            foreign.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            foreign.kill()

    logs_after = _run_cli(env, "logs")
    assert logs_after.returncode == 0, logs_after.stdout + logs_after.stderr
    assert "адаптер запущен" in (logs_after.stdout + logs_after.stderr)


def test_commands_stop_refuses_success_when_motion_stop_not_confirmed(
    cli_ctx: CliContext, tmp_path: Path
) -> None:
    """При отказе в подтверждении останова stop не сообщает успех и не убивает экземпляр."""
    adapter = _write_adapter(tmp_path)
    port = _free_port()
    config = _write_config(tmp_path, web_port=port)
    proc, record_path, _ready, env = _start_instance(
        cli_ctx,
        tmp_path,
        config,
        adapter,
        "local",
        "--simulate",
        "--headless",
        "--no-cameras",
        extra={"ADAPTER_STOP_REFUSE": "1"},
    )
    record = _read_record(record_path)
    _wait_api(port)
    try:
        refused = _run_cli(env, "stop", timeout=30.0, stdin=subprocess.DEVNULL)
        assert refused.returncode != 0, (
            "stop вернул успех при неподтверждённом останове движения:\n"
            f"{refused.stdout}\n{refused.stderr}"
        )
        text = refused.stdout + refused.stderr
        assert CYRILLIC.search(text)
        assert "не подтвержд" in text.lower() or "отказ" in text.lower(), (
            f"Нет русской причины отказа останова:\n{text}"
        )
        assert "Остановлено" not in text and "остановлен" not in text.lower(), (
            f"При отказе stop сообщил об успехе:\n{text}"
        )
        assert proc.poll() is None, "CLI run завершился несмотря на отказ останова"
        os.kill(record["pid"], 0)
        assert (Path(env["COBOT_STATE_DIR"]) / "instance.json").exists(), (
            "Состояние экземпляра удалено при отказе останова"
        )
    finally:
        # Аварийная уборка после проверки отказа: только собственный процесс.
        try:
            os.killpg(record["pgid"], signal.SIGKILL)
        except ProcessLookupError:
            pass
        try:
            os.kill(record["pid"], signal.SIGKILL)
        except ProcessLookupError:
            pass
        if proc.poll() is None:
            try:
                proc.wait(timeout=8.0)
            except subprocess.TimeoutExpired:
                proc.kill()
        state = Path(env["COBOT_STATE_DIR"]) / "instance.json"
        if state.exists():
            state.unlink()


def test_commands_restart_replaces_owned_instance(
    cli_ctx: CliContext, tmp_path: Path
) -> None:
    """restart останавливает принадлежащий экземпляр и запускает новый."""
    adapter = _write_adapter(tmp_path)
    port = _free_port()
    config = _write_config(tmp_path, web_port=port, cameras_enabled=True)
    ready = tmp_path / "restart-ready"
    env = _env(
        cli_ctx,
        tmp_path,
        config,
        adapter,
        record=tmp_path / "restart-record.json",
        ready=ready,
        extra={"ADAPTER_STOP_LOG": str(tmp_path / "restart-stop.jsonl")},
    )
    first = _start_cli(env, "run", "local", "--simulate", "--headless", "--no-cameras")
    try:
        first_pid = int(_wait_file(ready))
        _wait_api(port)
        ready.unlink()
        second = _start_cli(
            env,
            "restart",
            "local",
            "--simulate",
            "--headless",
            "--no-cameras",
        )
        try:
            second_pid = int(_wait_file(ready, timeout=20.0))
            assert second_pid != first_pid, "restart не запустил новый процесс"
            _wait_dead(first_pid)
            first_rc, first_out = _finish(first)
            assert first_rc == 0, f"первый run завершился с кодом {first_rc}:\n{first_out}"
            _wait_api(port)
            stop = _run_cli(env, "stop", timeout=30.0)
            assert stop.returncode == 0, stop.stdout + stop.stderr
            second_rc, second_out = _finish(second)
            assert second_rc == 0, f"restart завершился с кодом {second_rc}:\n{second_out}"
        finally:
            if second.poll() is None:
                second.kill()
    finally:
        if first.poll() is None:
            first.kill()
        _run_cli(env, "stop", timeout=15.0)
