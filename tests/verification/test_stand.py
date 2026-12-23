"""Проверки общего изолированного стенда, уникальности сессий и очистки."""

from __future__ import annotations

import os
import subprocess
import sys
import time
from pathlib import Path

import pytest

from tests.verification import stand


def test_s07_unique_sessions_detect_duplicate_before_reuse(tmp_path: Path) -> None:
    """Повтор идентификатора сессии выявляется до следующего запроса."""
    registry = stand.SessionRegistry()
    first = registry.issue(public_domain=151, drive_domain=17, partition="iiwa7_true_1")
    second = registry.issue(public_domain=151, drive_domain=17, partition="iiwa7_true_2")
    assert first.session_id != second.session_id
    assert first.partition != second.partition
    registry.assert_server_identity(first)
    registry.assert_server_identity(second)
    corrupted = stand.SessionIdentity(
        session_id=first.session_id,
        public_domain=second.public_domain,
        drive_domain=second.drive_domain,
        partition=second.partition,
    )
    with pytest.raises(stand.SessionReuseError, match="повтор"):
        registry.reject_reused(corrupted)
    with pytest.raises(stand.SessionReuseError, match="не зарегистрирована"):
        registry.assert_server_identity(
            stand.SessionIdentity(
                session_id="missing",
                public_domain=151,
                drive_domain=17,
                partition="iiwa7_true_1",
            )
        )


def test_aborted_setup_cleans_processes_and_marks_only_own_children(tmp_path: Path) -> None:
    """Обрыв setup и штатное закрытие не оставляют процессов сессии."""
    with stand.IsolatedStand.create(base=tmp_path) as isolated:
        with pytest.raises(stand.SetupAbortedError, match="Готовность"):
            isolated.spawn(
                [sys.executable, "-c", "import time; time.sleep(30)"],
                log_name="aborted.log",
                ready=lambda _path: False,
                timeout=0.2,
            )
        assert stand._alive_pids_with_marker(
            stand.SESSION_MARKER, isolated.identity.session_id
        ) == []
        process = isolated.spawn(
            [sys.executable, "-c", "import time; time.sleep(2)"],
            log_name="normal.log",
        )
        isolated._terminate_process(process)
        assert process.poll() is not None
        assert stand._alive_pids_with_marker(
            stand.SESSION_MARKER, isolated.identity.session_id
        ) == []
    assert stand._alive_pids_with_marker(
        stand.SESSION_MARKER, isolated.identity.session_id
    ) == []


def test_foreign_process_in_partition_blocks_start_and_observer_is_read_only(
    tmp_path: Path,
) -> None:
    """Чужой процесс в партитуре маскируется до старта; окружение наблюдателя меняет только домен."""
    registry = stand.SessionRegistry()
    isolated = stand.IsolatedStand.create(registry=registry, base=tmp_path)
    isolated.env["GZ_PARTITION"] = "iiwa7_foreign_check"
    isolated.identity = stand.SessionIdentity(
        session_id=isolated.identity.session_id,
        public_domain=isolated.identity.public_domain,
        drive_domain=isolated.identity.drive_domain,
        partition="iiwa7_foreign_check",
    )
    registry._issued[isolated.identity.session_id] = isolated.identity
    foreign = subprocess.Popen(
        [sys.executable, "-c", "import time; time.sleep(30)"],
        env={**os.environ, "GZ_PARTITION": isolated.identity.partition},
    )
    try:
        deadline = time.monotonic() + 3.0
        while (
            stand._alive_pids_with_marker(stand.PARTITION_MARKER, isolated.identity.partition)
            == []
            and time.monotonic() < deadline
        ):
            time.sleep(0.05)
        with pytest.raises(stand.SetupAbortedError, match="чужие процессы"):
            stand.check_no_readiness_or_foreign_node(isolated)
        observer = stand.MotionObserver(isolated)
        env = observer.drive_env()
        assert env["ROS_DOMAIN_ID"] == str(isolated.identity.drive_domain)
        assert isolated.env["ROS_DOMAIN_ID"] == str(isolated.identity.public_domain)
        assert observer.joint_positions == {f"joint{i}": [] for i in range(1, 8)}
    finally:
        foreign.terminate()
        foreign.wait(timeout=5)
        isolated.close()
