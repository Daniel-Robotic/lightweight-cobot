"""Общий изолированный стенд, наблюдатель и очистка для независимых проверок.

Стенд не подключается к реальному роботу и не публикует команды в привод:
он выделяет уникальные домены и каталоги, отслеживает только собственные
процессы по метке сессии и гарантирует очистку при штатном завершении и
обрыве подготовки.
"""

from __future__ import annotations

import os
import signal
import socket
import subprocess
import tempfile
import threading
import time
import uuid
from contextlib import ExitStack
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Sequence


SESSION_MARKER = "COBOT_VERIFICATION_SESSION_ID"
PARTITION_MARKER = "GZ_PARTITION"


class SessionReuseError(RuntimeError):
    """Повтор идентификатора сессии обнаружен до запуска следующего запроса."""


class SetupAbortedError(RuntimeError):
    """Подготовка стенда прервана до готовности."""


def _free_tcp_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return int(sock.getsockname()[1])


def _alive_pids_with_marker(marker: str, value: str) -> List[int]:
    needle = f"{marker}={value}".encode("utf-8")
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


def wait_no_marker_processes(
    marker: str,
    value: str,
    *,
    timeout: float = 6.0,
    terminate: bool = True,
) -> List[int]:
    """Ждёт исчезновения процессов с меткой; при необходимости завершает только их."""
    deadline = time.monotonic() + max(0.0, timeout)
    pids = _alive_pids_with_marker(marker, value)
    while pids and time.monotonic() < deadline:
        time.sleep(0.1)
        pids = _alive_pids_with_marker(marker, value)
    if not pids or not terminate:
        return pids
    for pid in pids:
        try:
            os.kill(pid, signal.SIGTERM)
        except OSError:
            pass
    deadline = time.monotonic() + 1.5
    while _alive_pids_with_marker(marker, value) and time.monotonic() < deadline:
        time.sleep(0.1)
    for pid in _alive_pids_with_marker(marker, value):
        try:
            os.kill(pid, signal.SIGKILL)
        except OSError:
            pass
    time.sleep(0.2)
    return _alive_pids_with_marker(marker, value)


@dataclass
class SessionIdentity:
    """Уникальная идентичность сессии стенда."""

    session_id: str
    public_domain: int
    drive_domain: int
    partition: str


class SessionRegistry:
    """Реестр выданных идентификаторов; ловит повтор до следующего запроса."""

    def __init__(self) -> None:
        self._issued: Dict[str, SessionIdentity] = {}
        self._lock = threading.Lock()

    def issue(
        self,
        *,
        public_domain: Optional[int] = None,
        drive_domain: Optional[int] = None,
        partition: Optional[str] = None,
    ) -> SessionIdentity:
        with self._lock:
            for _ in range(100):
                session_id = uuid.uuid4().hex
                if session_id not in self._issued:
                    break
            else:
                raise SessionReuseError("Не удалось выдать уникальный идентификатор сессии.")
            if public_domain is None:
                public_domain = 140 + (uuid.uuid4().int % 80)
            if drive_domain is None:
                drive_domain = 10 + (uuid.uuid4().int % 100)
            if drive_domain == public_domain:
                drive_domain = (drive_domain + 1) % 232
            if partition is None:
                partition = f"iiwa7_independent_{session_id[:12]}"
            identity = SessionIdentity(
                session_id=session_id,
                public_domain=int(public_domain),
                drive_domain=int(drive_domain),
                partition=str(partition),
            )
            self._issued[session_id] = identity
            return identity

    def assert_server_identity(self, identity: SessionIdentity) -> None:
        """Проверяет уникальность перед каждым запросом к серверу."""
        with self._lock:
            known = self._issued.get(identity.session_id)
            if known is None:
                raise SessionReuseError(
                    f"Сессия {identity.session_id!r} не зарегистрирована стендом."
                )
            if known.partition != identity.partition:
                raise SessionReuseError(
                    f"Повтор идентификатора сессии {identity.session_id!r} "
                    "с другой партитурой Gazebo."
                )

    def reject_reused(self, candidate: SessionIdentity) -> None:
        """Явно фиксирует повтор, например после порчи общей фикстуры S07."""
        with self._lock:
            if candidate.session_id in self._issued:
                raise SessionReuseError(
                    f"Обнаружен повтор идентификатора сессии до следующего запроса: "
                    f"{candidate.session_id!r}."
                )


@dataclass
class IsolatedStand:
    """Изолированные каталоги, окружение и уникальные домены одной сессии."""

    root: Path
    home: Path
    state: Path
    ros_logs: Path
    results: Path
    identity: SessionIdentity
    env: Dict[str, str]
    marker: str = SESSION_MARKER
    closed: bool = False
    _processes: List[subprocess.Popen] = field(default_factory=list)

    @classmethod
    def create(
        cls,
        *,
        registry: Optional[SessionRegistry] = None,
        base: Optional[Path] = None,
    ) -> "IsolatedStand":
        root = Path(tempfile.mkdtemp(prefix="iiwa-independent-", dir=str(base) if base else None))
        home = root / "home"
        state = root / "state"
        ros_logs = root / "ros_logs"
        results = root / "results"
        for directory in (home, state, ros_logs, results):
            directory.mkdir(parents=True, exist_ok=True)
        registry = registry or SessionRegistry()
        identity = registry.issue()
        env = {
            "HOME": str(home),
            "USER": os.environ.get("USER", "daniel"),
            "PATH": os.environ.get(
                "PATH", "/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
            ),
            "LANG": "C.UTF-8",
            "LC_ALL": "C.UTF-8",
            "PYTHONIOENCODING": "utf-8",
            "COBOT_STATE_DIR": str(state),
            "ROS_LOG_DIR": str(ros_logs),
            "ROS_HOME": str(home / ".ros"),
            "ROS_DOMAIN_ID": str(identity.public_domain),
            "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
            "GZ_PARTITION": identity.partition,
            SESSION_MARKER: identity.session_id,
        }
        return cls(
            root=root,
            home=home,
            state=state,
            ros_logs=ros_logs,
            results=results,
            identity=identity,
            env=env,
        )

    def spawn(
        self,
        command: Sequence[str],
        *,
        log_name: str = "process.log",
        ready: Optional[Callable[[Path], bool]] = None,
        timeout: float = 30.0,
        cwd: Optional[Path] = None,
    ) -> subprocess.Popen:
        """Запускает собственный процесс в отдельной группе с меткой сессии."""
        if self.closed:
            raise SetupAbortedError("Стенд уже закрыт.")
        log_path = self.root / log_name
        handle = log_path.open("w", encoding="utf-8")
        try:
            proc = subprocess.Popen(
                list(command),
                cwd=str(cwd or self.root),
                env=self.env,
                stdout=handle,
                stderr=subprocess.STDOUT,
                start_new_session=True,
                text=True,
            )
        finally:
            handle.close()
        self._processes.append(proc)
        if ready is not None:
            deadline = time.monotonic() + timeout
            try:
                while time.monotonic() < deadline:
                    if ready(log_path):
                        return proc
                    if proc.poll() is not None:
                        raise SetupAbortedError(
                            f"Процесс завершился с кодом {proc.returncode} до готовности: {log_path}"
                        )
                    time.sleep(0.05)
                raise SetupAbortedError(f"Готовность не подтверждена за {timeout} с: {log_path}")
            except BaseException:
                self._terminate_process(proc)
                raise
        return proc

    def _terminate_process(self, proc: subprocess.Popen) -> None:
        if proc.poll() is not None:
            return
        try:
            os.killpg(proc.pid, signal.SIGINT)
        except OSError:
            pass
        try:
            proc.wait(timeout=3.0)
            return
        except subprocess.TimeoutExpired:
            pass
        try:
            os.killpg(proc.pid, signal.SIGTERM)
        except OSError:
            pass
        try:
            proc.wait(timeout=2.0)
            return
        except subprocess.TimeoutExpired:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except OSError:
                pass
            proc.wait(timeout=3.0)

    def close(self) -> None:
        """Останавливает только свои процессы и проверяет отсутствие утечек."""
        if self.closed:
            return
        for proc in reversed(self._processes):
            try:
                self._terminate_process(proc)
            except Exception:
                pass
        remaining = wait_no_marker_processes(
            self.marker, self.identity.session_id, timeout=2.0, terminate=True
        )
        partition_left = wait_no_marker_processes(
            PARTITION_MARKER, self.identity.partition, timeout=0.5, terminate=False
        )
        self.closed = True
        if remaining or partition_left:
            raise AssertionError(
                "После очистки остались процессы сессии: "
                f"по метке {remaining}, по партитуре {partition_left}"
            )

    def __enter__(self) -> "IsolatedStand":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()


class MotionObserver:
    """Наблюдатель только для чтения: /joint_states, /clock, статус и привод."""

    def __init__(
        self,
        stand: IsolatedStand,
        *,
        joints: Optional[Sequence[str]] = None,
        drive_domain: Optional[int] = None,
    ) -> None:
        self.stand = stand
        self.joints = list(joints or [f"joint{i}" for i in range(1, 8)])
        self.drive_domain = int(
            stand.identity.drive_domain if drive_domain is None else drive_domain
        )
        self._node = None
        self._executor_thread: Optional[threading.Thread] = None
        self._owns_rclpy = False
        self.joint_positions: Dict[str, List[float]] = {name: [] for name in self.joints}
        self.joint_stamps: Dict[str, List[float]] = {name: [] for name in self.joints}
        self.clock_samples: List[tuple[float, float]] = []
        self.motion_states: List[str] = []
        self.drive_events: List[dict] = []
        self._lock = threading.Lock()

    def start(self) -> None:
        """Поднимает только подписчиков наблюдения без публикаций в привод."""
        old_domain = os.environ.get("ROS_DOMAIN_ID")
        os.environ["ROS_DOMAIN_ID"] = self.stand.env["ROS_DOMAIN_ID"]
        try:
            import rclpy
            from rclpy.node import Node
            from rclpy.qos import qos_profile_sensor_data
            from rosgraph_msgs.msg import Clock
            from sensor_msgs.msg import JointState
        finally:
            if old_domain is None:
                os.environ.pop("ROS_DOMAIN_ID", None)
            else:
                os.environ["ROS_DOMAIN_ID"] = old_domain
        if not rclpy.ok():
            rclpy.init()
            self._owns_rclpy = True
        node = Node(f"verification_observer_{self.stand.identity.session_id[:8]}")
        self._node = node

        def on_clock(msg) -> None:
            stamp = msg.clock.sec + 1e-9 * msg.clock.nanosec
            with self._lock:
                self.clock_samples.append((time.monotonic(), stamp))
                if len(self.clock_samples) > 10000:
                    self.clock_samples = self.clock_samples[-5000:]

        def on_joints(msg) -> None:
            positions = dict(zip(list(msg.name), list(msg.position)))
            with self._lock:
                for name in self.joints:
                    if name in positions:
                        self.joint_positions[name].append(float(positions[name]))
                        self.joint_stamps[name].append(time.monotonic())

        node.create_subscription(Clock, "/clock", on_clock, qos_profile_sensor_data)
        node.create_subscription(
            JointState, "/joint_states", on_joints, qos_profile_sensor_data
        )
        self._executor_thread = threading.Thread(
            target=self._spin, name="verification-observer", daemon=True
        )
        self._executor_thread.start()

    def _spin(self) -> None:
        try:
            while self._node is not None:
                import rclpy

                rclpy.spin_once(self._node, timeout_sec=0.05)
        except Exception:
            pass

    def drive_env(self) -> Dict[str, str]:
        """Окружение отдельного только читающего наблюдателя домена привода."""
        env = dict(self.stand.env)
        env["ROS_DOMAIN_ID"] = str(self.drive_domain)
        return env

    def sim_time(self) -> Optional[float]:
        with self._lock:
            return self.clock_samples[-1][1] if self.clock_samples else None

    def monotonic_at_last_clock(self) -> Optional[float]:
        with self._lock:
            return self.clock_samples[-1][0] if self.clock_samples else None

    def latest_joint_positions(self) -> Dict[str, float]:
        with self._lock:
            return {
                name: values[-1]
                for name, values in self.joint_positions.items()
                if values
            }

    def drift(self, before: Dict[str, float], after: Dict[str, float]) -> float:
        common = set(before) & set(after)
        if not common:
            return 0.0
        return max(abs(float(after[name]) - float(before[name])) for name in common)

    def stop(self) -> None:
        node = self._node
        self._node = None
        if self._executor_thread is not None:
            self._executor_thread.join(timeout=2.0)
            self._executor_thread = None
        if node is not None:
            try:
                node.destroy_node()
            except Exception:
                pass
        if self._owns_rclpy:
            try:
                import rclpy

                rclpy.shutdown()
            except Exception:
                pass
            self._owns_rclpy = False


def check_no_readiness_or_foreign_node(
    stand: IsolatedStand,
    *,
    partition_processes: Optional[Sequence[int]] = None,
) -> None:
    """Проверяет отсутствие чужих процессов в выбранной партитуре до старта."""
    foreign = [
        pid
        for pid in _alive_pids_with_marker(PARTITION_MARKER, stand.identity.partition)
        if str(pid) not in {str(item) for item in (partition_processes or [])}
    ]
    if foreign:
        raise SetupAbortedError(
            f"В партитуре {stand.identity.partition!r} уже есть чужие процессы: {foreign}"
        )
