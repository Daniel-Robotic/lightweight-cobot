from __future__ import annotations

import atexit
import json
import os
import signal
import socket
import subprocess
import threading
import time
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Sequence

from rich.progress import BarColumn, Progress, SpinnerColumn, TextColumn

from cobot.ui import console, done, header

# Тип опционального колбэка, вызываемого для каждой строки потокового вывода.
LineHook = Callable[[str], None]

# Реестр всех живых подпроцессов, чтобы обработчик сигнала мог завершить их при выходе.
# Сопоставляет pid -> Popen. Защищён блокировкой, так как процессы создаются и завершаются в разных вызовах.
_procs: Dict[int, subprocess.Popen] = {}
_procs_lock = threading.Lock()
_handlers_installed = False


def _register(proc: subprocess.Popen) -> None:
    with _procs_lock:
        _procs[proc.pid] = proc


def _unregister(proc: subprocess.Popen) -> None:
    with _procs_lock:
        _procs.pop(proc.pid, None)


def _kill_proc(proc: subprocess.Popen) -> None:
    """Завершает процесс и всё, что он породил.

    Три стратегии по способу запуска: пользовательский kill_fn (например,
    ``docker kill``); процесс в новой сессии (ros2 launch — все узлы делят
    сессию, поэтому ``pkill -s`` достаёт каждый); иначе группа процессов
    (SIGTERM, затем SIGKILL) или сам процесс.
    """
    if proc.poll() is not None:
        return

    kill_fn = getattr(proc, "_cobot_kill_fn", None)
    if kill_fn is not None:
        try:
            kill_fn()
            try:
                proc.wait(timeout=5)
                return
            except subprocess.TimeoutExpired:
                pass
        except Exception:
            pass

    if getattr(proc, "_cobot_new_session", False):
        try:
            sid = os.getsid(proc.pid)
            subprocess.run(["pkill", "-TERM", "-s", str(sid)],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            try:
                proc.wait(timeout=3)
                return
            except subprocess.TimeoutExpired:
                subprocess.run(["pkill", "-KILL", "-s", str(sid)],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                return
        except Exception:
            pass

    try:
        pgid = os.getpgid(proc.pid)
        os.killpg(pgid, signal.SIGTERM)
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            os.killpg(pgid, signal.SIGKILL)
    except Exception:
        try:
            proc.terminate()
        except Exception:
            pass


def kill_all() -> None:
    """Завершает каждый зарегистрированный подпроцесс.

    Используется обработчиком сигнала и очисткой при выходе.
    """
    with _procs_lock:
        procs = list(_procs.values())
    for proc in procs:
        _kill_proc(proc)


def _on_sigint(signum, frame):  # noqa: ANN001
    """Обработчик SIGINT: останавливает потомков, печатает отмену и выходит с кодом 130."""
    kill_all()
    console.print("\n[yellow]Прервано пользователем (Ctrl-C).[/yellow]")
    raise SystemExit(130)


def _on_sigterm(signum, frame):  # noqa: ANN001
    """Обработчик SIGTERM: останавливает только собственные дочерние процессы."""
    kill_all()
    console.print("\n[yellow]Запущенные процессы остановлены по сигналу завершения.[/yellow]")
    raise SystemExit(143)


def install_signal_handlers() -> None:
    """Устанавливает обработчики SIGINT и SIGTERM и очистку atexit ровно один раз."""
    global _handlers_installed
    if _handlers_installed:
        return
    _handlers_installed = True
    signal.signal(signal.SIGINT, _on_sigint)
    signal.signal(signal.SIGTERM, _on_sigterm)
    atexit.register(kill_all)


def spawn(
    cmd: Sequence[str],
    *,
    env: Optional[dict] = None,
    cwd: Optional[str] = None,
    new_session: bool = False,
    shell: bool = False,
    kill_fn: Optional[Callable] = None,
) -> subprocess.Popen:
    """Start a subprocess with merged stdout/stderr as text, register it, and return it.

    new_session=True puts the process in its own session/process-group so the whole
    tree (e.g. all ros2 launch nodes) can be torn down with one signal. kill_fn is an
    optional custom teardown (e.g. ``docker kill``) used by the cleanup logic.

    Запускает подпроцесс с объединённым stdout/stderr в текстовом режиме, регистрирует
    его и возвращает. new_session=True помещает процесс в собственную сессию/группу.
    kill_fn — опциональная функция завершения (например ``docker kill``) для очистки.
    """
    proc = subprocess.Popen(
        cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        env=env,
        cwd=cwd,
        start_new_session=new_session,
        shell=shell,
    )
    proc._cobot_new_session = new_session  # type: ignore[attr-defined]
    proc._cobot_kill_fn = kill_fn  # type: ignore[attr-defined]
    _register(proc)
    return proc


def stream(
    cmd: Sequence[str],
    *,
    env: Optional[dict] = None,
    cwd: Optional[str] = None,
    on_line: Optional[LineHook] = None,
    new_session: bool = False,
    shell: bool = False,
    echo: bool = True,
    kill_fn: Optional[Callable] = None,
) -> int:
    """Run a command and stream every output line to the console (and on_line hook).

    Returns the process exit code. SIGKILL (-9) / SIGTERM (-15) are returned as-is so
    callers can treat user cancellation differently from real failures.

    Запускает команду и транслирует каждую строку вывода в консоль (и в колбэк on_line).
    Возвращает код возврата процесса. SIGKILL (-9) / SIGTERM (-15) возвращаются как есть,
    чтобы вызывающий код мог отличать отмену пользователем от реальных ошибок.
    """
    proc = spawn(cmd, env=env, cwd=cwd, new_session=new_session, shell=shell, kill_fn=kill_fn)
    try:
        for line in proc.stdout:
            s = line.rstrip()
            if on_line is not None:
                on_line(s)
            elif echo and s:
                console.print(f"  [dim]{_escape(s)}[/dim]")
        proc.wait()
    finally:
        _unregister(proc)
    return proc.returncode


def _escape(s: str) -> str:
    """Escape Rich markup so raw command output is never interpreted as markup.
    Экранирует разметку Rich, чтобы сырой вывод команды не интерпретировался как разметка.
    """
    return s.replace("[", "\\[")


# Прогресс-бар, прилипающий к низу, пока строки журнала прокручиваются выше.
def make_progress() -> Progress:
    """Create a Progress with a spinner, bar, percentage, and description column.
    Создаёт Progress со спиннером, баром, процентами и колонкой описания.
    """
    return Progress(
        SpinnerColumn(),
        BarColumn(bar_width=30),
        TextColumn("[progress.percentage]{task.percentage:>3.0f}%"),
        TextColumn("[dim]{task.description}[/dim]"),
        console=console,
        transient=True,
    )


def run_step(
    title: str,
    cmd: Sequence[str],
    *,
    env: Optional[dict] = None,
    cwd: Optional[str] = None,
    new_session: bool = False,
    shell: bool = False,
    show_progress: bool = True,
    total: float = 100.0,
    parse_progress: Optional[Callable[[str], Optional[tuple]]] = None,
    on_line: Optional[LineHook] = None,
    success_msg: str = "",
    fail_msg: str = "",
    finish: bool = True,
) -> int:
    """Run one command as a self-contained "block": header, live log + progress, status.

    parse_progress(line) may return (pct, label) to advance the bar, or None to ignore.
    Returns the exit code. Prints a ✓/✗ line unless finish=False (used when chaining
    several commands under one header).

    Запускает одну команду как самодостаточный "блок": заголовок, живой лог + прогресс,
    статус. parse_progress(line) может вернуть (pct, label) для продвижения бара или None.
    Возвращает код возврата. Печатает строку ✓/✗, если finish=True (иначе — при цепочке
    нескольких команд под одним заголовком).
    """
    if title:
        header(title)

    if not show_progress:
        rc = stream(cmd, env=env, cwd=cwd, on_line=on_line,
                    new_session=new_session, shell=shell)
    else:
        progress = make_progress()
        with progress:
            task = progress.add_task("", total=total)

            def _line(s: str) -> None:
                if parse_progress is not None:
                    parsed = parse_progress(s)
                    if parsed is not None:
                        pct, label = parsed
                        progress.update(task, completed=pct,
                                        description=label or "")
                if on_line is not None:
                    on_line(s)
                elif s:
                    progress.console.print(f"  [dim]{_escape(s)}[/dim]")

            rc = stream(cmd, env=env, cwd=cwd, on_line=_line,
                        new_session=new_session, shell=shell)
            progress.update(task, completed=total)

    ok = rc in (0, -9, -15)
    if finish:
        if ok:
            done(True, success_msg or "Готово")
        else:
            done(False, fail_msg or f"Команда завершилась с кодом {rc}")
    return rc


# Живой контекст прогресса для задач, выполняющих несколько команд или работу
# на Python и управляющих прогрессом вручную. Отдаёт контроллер с .log()/.set().
class StepProgress:
    """Manual progress controller used as a context manager.

    Usage:
        with StepProgress("Building") as p:
            p.set(10, "step one")
            p.log("some output")

    Ручной контроллер прогресса, используемый как менеджер контекста.
    """

    def __init__(self, title: str, total: float = 100.0, show: bool = True):
        if title:
            header(title)
        self._total = total
        self._show = show
        self._progress: Optional[Progress] = None
        self._task = None

    def __enter__(self) -> "StepProgress":
        if self._show:
            self._progress = make_progress()
            self._progress.__enter__()
            self._task = self._progress.add_task("", total=self._total)
        return self

    def set(self, pct: float, label: str = "") -> None:
        if self._progress is not None:
            self._progress.update(self._task, completed=pct, description=label or "")

    def log(self, line: str, style: str = "dim") -> None:
        out = self._progress.console if self._progress is not None else console
        if line == "":
            out.print()
        else:
            out.print(f"  [{style}]{_escape(line)}[/{style}]" if style else f"  {line}")

    def raw(self, renderable) -> None:
        """Print a pre-built Rich renderable/markup string without escaping.
        Печатает готовый Rich-объект/строку с разметкой без экранирования.
        """
        out = self._progress.console if self._progress is not None else console
        out.print(renderable)

    def __exit__(self, exc_type, exc, tb) -> None:
        if self._progress is not None:
            self._progress.__exit__(exc_type, exc, tb)
            self._progress = None


# ---------------------------------------------------------------------------
# Учёт ресурсов экземпляра: состояние, процессы, сигналы, порты, журнал
# ---------------------------------------------------------------------------


def state_root() -> Path:
    """Возвращает каталог состояния экземпляров проекта.

    Приоритет: переменная COBOT_STATE_DIR (изоляция тестов), затем
    XDG_STATE_HOME, затем ~/.local/state.
    """
    explicit = os.environ.get("COBOT_STATE_DIR", "").strip()
    if explicit:
        root = Path(explicit)
    else:
        xdg = os.environ.get("XDG_STATE_HOME", "").strip()
        base = Path(xdg) if xdg else Path.home() / ".local" / "state"
        root = base / "lightweight-cobot"
    root.mkdir(parents=True, exist_ok=True)
    return root


def instance_state_path() -> Path:
    """Возвращает путь к файлу состояния текущего экземпляра проекта."""
    return state_root() / "instance.json"


def instance_dir(instance_id: str) -> Path:
    """Возвращает каталог временных файлов конкретного экземпляра."""
    path = state_root() / "instances" / str(instance_id)
    path.mkdir(parents=True, exist_ok=True)
    return path


def log_dir() -> Path:
    """Возвращает каталог журналов экземпляров."""
    path = state_root() / "logs"
    path.mkdir(parents=True, exist_ok=True)
    return path


def read_instance_state() -> Optional[Dict[str, Any]]:
    """Читает сохранённое состояние экземпляра или возвращает None."""
    path = instance_state_path()
    if not path.is_file():
        return None
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    return data if isinstance(data, dict) else None


def write_instance_state(state: Dict[str, Any]) -> None:
    """Атомарно записывает состояние экземпляра в файл."""
    path = instance_state_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(state, ensure_ascii=False, indent=2), encoding="utf-8")
    os.replace(tmp, path)


def remove_instance_state(instance_id: Optional[str] = None) -> None:
    """Удаляет файл состояния, только если он относится к указанному экземпляру."""
    path = instance_state_path()
    if not path.is_file():
        return
    if instance_id is not None:
        current = read_instance_state()
        if current is not None and current.get("instance_id") != instance_id:
            return
    try:
        path.unlink()
    except FileNotFoundError:
        pass


def proc_start_time(pid: int) -> Optional[int]:
    """Возвращает время запуска процесса из /proc/<pid>/stat (поле 22)."""
    try:
        text = Path(f"/proc/{int(pid)}/stat").read_text(encoding="utf-8")
        rest = text.rsplit(")", 1)[1].split()
        return int(rest[19])
    except (OSError, ValueError, IndexError):
        return None


def _proc_marker_matches(pid: int, instance_id: str) -> bool:
    """Проверяет маркер COBOT_INSTANCE_ID в окружении процесса."""
    try:
        raw = Path(f"/proc/{int(pid)}/environ").read_bytes()
    except OSError:
        return False
    marker = f"COBOT_INSTANCE_ID={instance_id}".encode("utf-8")
    return marker in raw.split(b"\0")


def process_is_owned(
    pid: int,
    starttime: Optional[int],
    instance_id: Optional[str],
    *,
    require_marker: bool = True,
) -> bool:
    """Проверяет, что процесс жив и принадлежит записанному экземпляру.

    Сверяются время запуска из /proc и маркер окружения, чтобы повторный stop
    не затронул чужой процесс с тем же PID.
    """
    try:
        pid = int(pid)
    except (TypeError, ValueError):
        return False
    if pid <= 0:
        return False
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return False
    if starttime is not None and proc_start_time(pid) != int(starttime):
        return False
    if instance_id and require_marker:
        if not _proc_marker_matches(pid, str(instance_id)):
            return False
    return True


def _pid_running(pid: int) -> bool:
    """Возвращает True, если процесс существует и ещё не стал зомби."""
    if proc_start_time(pid) is None:
        return False
    try:
        state = Path(f"/proc/{int(pid)}/stat").read_text(encoding="utf-8").rsplit(")", 1)[1].split()[0]
    except (OSError, IndexError):
        return False
    return state != "Z"


def terminate_owned_process(state: Dict[str, Any], grace: float = 5.0) -> bool:
    """Завершает только принадлежащий экземпляру процесс и его группу.

    Возвращает True, если процесс был опознан и ему отправлен сигнал; False,
    если запись устарела или PID уже занят чужим процессом.
    """
    pid = state.get("pid")
    if not isinstance(pid, int):
        return False
    instance_id = str(state.get("instance_id", ""))
    starttime = state.get("starttime")
    if not process_is_owned(pid, starttime, instance_id):
        return False

    pgid = state.get("pgid")
    use_group = isinstance(pgid, int) and pgid > 0 and pgid == pid
    try:
        if use_group:
            os.killpg(pgid, signal.SIGTERM)
        else:
            os.kill(pid, signal.SIGTERM)
    except ProcessLookupError:
        return True
    except PermissionError:
        return False

    deadline = time.monotonic() + max(0.0, float(grace))
    while time.monotonic() < deadline:
        if not _pid_running(pid):
            break
        time.sleep(0.05)
    else:
        try:
            if use_group:
                os.killpg(pgid, signal.SIGKILL)
            else:
                os.kill(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        except PermissionError:
            pass
        kill_deadline = time.monotonic() + 2.0
        while time.monotonic() < kill_deadline and _pid_running(pid):
            time.sleep(0.05)

    # Добиваем оставшихся потомков собственной группы процессов.
    if use_group:
        try:
            os.killpg(pgid, signal.SIGKILL)
        except (ProcessLookupError, PermissionError):
            pass
    return True


def port_is_free(host: str, port: int) -> bool:
    """Проверяет возможность занять TCP-порт по указанному адресу."""
    bind_host = host.strip() if host and host.strip() else "0.0.0.0"
    family = socket.AF_INET6 if ":" in bind_host else socket.AF_INET
    with socket.socket(family, socket.SOCK_STREAM) as sock:
        # SO_REUSEADDR позволяет отличить активного слушателя от TIME_WAIT
        # после остановки собственного экземпляра.
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.bind((bind_host, int(port)))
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


def port_accepts_connections(host: str, port: int, timeout: float = 0.2) -> bool:
    """Проверяет, принимает ли кто-либо соединения на порту."""
    try:
        with socket.create_connection((host, int(port)), timeout=timeout):
            return True
    except OSError:
        return False
