"""Останов экземпляра проекта: движение, собственные процессы и ресурсы.

Сначала запрашивается контролируемый останов активного движения через
API /api/v1/motion/stop и ожидается подтверждение stop_confirmed. При отказе
или недоступности подтверждения команда не сообщает об успехе и не завершает
процессы. После подтверждения завершаются только процессы, сигналы, порты и
окна, записанные за этим экземпляром. Параллельные stop сериализуются
блокировкой, поэтому повторный вызов видит уже очищенное состояние.
"""

from __future__ import annotations

import argparse
import fcntl
import json
import os
import subprocess
import time
import urllib.error
import urllib.request
from pathlib import Path
from typing import Any, Dict, Optional, Tuple

from cobot import container_runtime, process, ui
from cobot.ui import done

_PROJECT_DIR = Path(__file__).parent.parent.parent


def _timeout_from_env() -> float:
    """Возвращает таймаут ожидания подтверждения останова движения."""
    raw = os.environ.get("COBOT_STOP_TIMEOUT", "10").strip()
    try:
        value = float(raw)
    except ValueError:
        return 10.0
    return max(0.2, value)


def _json_request(
    method: str,
    url: str,
    payload: Optional[Dict[str, Any]],
    timeout: float = 2.0,
) -> Dict[str, Any]:
    """Выполняет HTTP-запрос к API и разбирает JSON-ответ."""
    data = None
    headers = {"Accept": "application/json"}
    if payload is not None:
        data = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        headers["Content-Type"] = "application/json; charset=utf-8"
    request = urllib.request.Request(url, data=data, headers=headers, method=method)
    with urllib.request.urlopen(request, timeout=timeout) as response:
        raw = response.read().decode("utf-8")
    parsed = json.loads(raw) if raw else {}
    return parsed if isinstance(parsed, dict) else {}


def _wait_stop_confirmed(api: Dict[str, Any], timeout: float) -> Tuple[bool, str]:
    """Запрашивает останов движения и ждёт подтверждения stop_confirmed."""
    if not api.get("enabled", False):
        return True, "API /api/v1 отключён в этом экземпляре; подтверждение через API не требуется."
    host = str(api.get("host") or "127.0.0.1")
    port = int(api.get("port", 0) or 0)
    if port <= 0:
        return False, "Не указан порт API /api/v1 для запроса останова движения."
    base = f"http://{host}:{port}"
    deadline = time.monotonic() + max(0.2, float(timeout))
    request_timeout = max(5.0, min(30.0, float(timeout)))
    last_reason = "API /api/v1 не ответил на запрос останова движения."
    sent = False
    while time.monotonic() < deadline:
        try:
            if not sent:
                response = _json_request(
                    "POST",
                    f"{base}/api/v1/motion/stop",
                    {"reason": "Останов через cobot stop"},
                    timeout=request_timeout,
                )
                sent = True
            else:
                response = _json_request(
                    "GET",
                    f"{base}/api/v1/motion/stop/status",
                    None,
                    timeout=request_timeout,
                )
            if response.get("stop_confirmed") is True:
                return True, str(response.get("message") or "Останов движения подтверждён.")
            if response.get("message"):
                last_reason = str(response["message"])
            elif response.get("detail"):
                last_reason = str(response["detail"])
        except urllib.error.HTTPError as exc:
            try:
                body = exc.read().decode("utf-8", errors="replace")
            except Exception:
                body = ""
            last_reason = f"HTTP {exc.code}: {body.strip() or exc.reason}"
        except (urllib.error.URLError, OSError, ValueError, json.JSONDecodeError) as exc:
            last_reason = str(exc)
        time.sleep(0.1)
    return False, last_reason


def _docker_container_owned(container: str, instance_id: str) -> bool:
    """Проверяет по метке, что Docker-контейнер принадлежит экземпляру."""
    if not container:
        return False
    result = subprocess.run(
        ["docker", "inspect", "--format", "{{index .Config.Labels \"cobot.instance\"}}", container],
        capture_output=True,
        text=True,
    )
    if result.returncode != 0:
        return False
    return result.stdout.strip() == instance_id


def _cleanup_instance(state: Dict[str, Any]) -> None:
    """Очищает временные файлы и запись экземпляра, не трогая чужие ресурсы."""
    instance_id = str(state.get("instance_id", ""))
    inst_dir_text = str(state.get("instance_dir", "") or "")
    if inst_dir_text:
        inst_dir = Path(inst_dir_text)
        if inst_dir.exists():
            import shutil

            shutil.rmtree(inst_dir, ignore_errors=True)
    process.remove_instance_state(instance_id or None)


def _stop_running_locked(timeout: Optional[float], *, quiet: bool) -> int:
    """Останавливает принадлежащий экземпляр под блокировкой."""
    state = process.read_instance_state()
    if state is None:
        if not quiet:
            ui.info("Активный экземпляр не запущен. Останавливать нечего.")
        return 0

    instance_id = str(state.get("instance_id", ""))
    pid = int(state.get("pid", 0) or 0)
    owned = process.process_is_owned(pid, state.get("starttime"), instance_id)
    from cobot.commands.windows import close_all
    if not owned:
        close_all(state)
        # Повторный stop или устаревшая запись: чужие процессы не затрагиваются.
        _cleanup_instance(state)
        if not quiet:
            ui.info(
                "Запись экземпляра устарела: его процесс уже завершён. "
                "Чужие процессы не затрагиваются."
            )
        return 0

    api = state.get("api") or {}
    if isinstance(api, dict) and api.get("enabled", False):
        stop_timeout = _timeout_from_env() if timeout is None else float(timeout)
        confirmed, reason = _wait_stop_confirmed(api, stop_timeout)
        if not confirmed:
            ui.error(
                "Останов активного движения не подтверждён: "
                f"{reason}. Экземпляр оставлен запущенным; повторите cobot stop "
                "или устраните причину."
            )
            return 1
        if not quiet:
            ui.info(f"Останов движения подтверждён: {reason}")

    close_all(state)
    container = state.get("container") or ""
    process_kind = str(state.get("process_kind", ""))
    container_stopped = False
    if process_kind == "docker" and container:
        if _docker_container_owned(container, instance_id):
            container_stopped = container_runtime.stop_container(
                container, instance_id=instance_id, grace=15.0
            )

    if process.process_is_owned(
        int(state.get("pid", 0)),
        state.get("starttime"),
        instance_id,
    ):
        if not process.terminate_owned_process(state) and not container_stopped:
            # Процесс мог завершиться между проверкой и сигналом.
            ui.error(
                "Не удалось подтвердить принадлежность процесса экземпляру. "
                "Сигналы не отправлены; проверьте состояние вручную."
            )
            return 1
    elif not container_stopped:
        ui.error(
            "Не удалось подтвердить принадлежность процесса экземпляру. "
            "Сигналы не отправлены; проверьте состояние вручную."
        )
        return 1

    # Проверяем освобождение только собственных портов.
    hosts = state.get("port_hosts") or {}
    ports = state.get("ports") or {}
    for name, port in ports.items():
        if isinstance(port, int) and port > 0:
            host = str(hosts.get(name, "0.0.0.0"))
            process.wait_port_free(host, port, timeout=3.0)

    _cleanup_instance(state)
    if not quiet:
        done(True, "Экземпляр остановлен")
    return 0


def stop_running(timeout: Optional[float] = None, *, quiet: bool = False) -> int:
    """Останавливает текущий принадлежащий экземпляр; возвращает код выхода."""
    lock_path = process.state_root() / "stop.lock"
    try:
        lock_handle = lock_path.open("a")
    except OSError:
        return _stop_running_locked(timeout, quiet=quiet)
    with lock_handle as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        return _stop_running_locked(timeout, quiet=quiet)


def register(subparsers: argparse._SubParsersAction) -> None:
    """Регистрирует подкоманду stop."""
    parser = subparsers.add_parser(
        "stop",
        help="остановить экземпляр проекта с подтверждением останова движения",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=None,
        help="таймаут ожидания подтверждения останова движения, с",
    )
    parser.set_defaults(func=run)


def run(args: argparse.Namespace) -> None:
    """Точка входа команды stop."""
    code = stop_running(getattr(args, "timeout", None))
    if code != 0:
        raise SystemExit(code)
