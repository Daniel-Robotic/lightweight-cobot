"""Аварийный сценарий этапа 16: потеря обратной связи во время останова.

Во время контролируемого останова реальной симуляции отключается
joint_state_broadcaster (выдача /joint_states прекращается). Автотест обязан
за ограниченное время подтвердить FAULT и независимый защитный останов,
отсутствие новых целей приводу и не зависнуть; трасса и диагностика
сохраняются в каталог артефактов запуска.
"""

from __future__ import annotations

import json
import re
import threading
import time
from pathlib import Path
from typing import Any, Dict, List

import httpx

from tests.system import harness


CYRILLIC = re.compile(r"[А-Яа-яЁё]")


def _offset_target(joints: List[float], delta: float) -> List[float]:
    """Строит цель по joint1 в допустимом диапазоне."""
    target = [float(value) for value in joints]
    candidate = float(joints[0]) + float(delta)
    if candidate > 2.6 or candidate < -2.6:
        candidate = float(joints[0]) - float(delta)
    target[0] = max(-2.6, min(2.6, candidate))
    return target


def _wait_idle_unlocked(api: harness.ApiServer, timeout: float = 40.0) -> Dict[str, Any]:
    """Ждёт IDLE/READY без блокировки, снимая FAULT/LOCKED при необходимости."""

    def check() -> Any:
        status = api.motion_status()
        state = str(status.get("state", ""))
        if state in ("IDLE", "READY") and not status.get("locked"):
            return status
        if state == "FAULT" or status.get("locked") or state == "LOCKED":
            reset = api.post(
                "/api/v1/motion/reset",
                {"reason": "Подготовка аварийного сценария"},
                timeout=30.0,
            )
            assert reset.status_code == 200, reset.text
        return None

    return harness.wait_until(
        check,
        timeout=timeout,
        interval=0.1,
        message="IDLE/READY перед аварийным сценарием",
    )


def test_emergency_feedback_loss_during_stop_faults_without_hang(
    tmp_path: Path,
) -> None:
    """Останов + прекращение /joint_states → FAULT, нет новых целей, нет зависания."""
    artifacts = harness.artifact_root(tmp_path)
    workdir = tmp_path / "emergency-work"
    workdir.mkdir(parents=True, exist_ok=True)
    api_port = harness.free_port()
    setting = harness.write_setting(
        workdir / "setting.yaml",
        web_port=api_port,
        viewer="headless",
        web_enabled=True,
        cameras=False,
    )
    launch = harness.LaunchSession(
        setting,
        workdir / "runtime",
        name="emergency",
        artifacts=artifacts,
        viewer="headless",
        viz_port=0,
        timeout=35.0,
    )
    api = harness.ApiServer(api_port)
    helper: harness.SwitchHelper | None = None
    stop_thread: threading.Thread | None = None
    started = time.monotonic()
    details: Dict[str, Any] = {}
    try:
        log = launch.wait_ready(timeout=75.0)
        assert "IIWAHardwareInterface" not in log, "В симуляции обнаружен FRI-плагин"
        api.wait_ready(timeout=60.0, require_cameras=False)
        helper = harness.SwitchHelper(
            workdir / "switch", launch.env, launch.drive_domain
        )
        helper.wait_ready(timeout=30.0)

        _wait_idle_unlocked(api)
        q_start = api.joints()
        target = _offset_target(q_start, 0.35)
        body = {
            "joints": target,
            "pipeline": "pilz",
            "planner": "PTP",
            "velocity_scale": 0.3,
            "acceleration_scale": 0.15,
            "mode": "plan_and_execute",
        }
        response = api.post("/api/v1/motion/joints", body, timeout=20.0)
        assert response.status_code == 202, response.text
        accepted = response.json()
        task_id = str(accepted.get("task_id", ""))
        assert task_id and accepted.get("state") == "queued", accepted
        harness.wait_until(
            lambda: api.motion_status().get("state") == "EXECUTING"
            and max(abs(a - b) for a, b in zip(api.joints(), q_start)) > 0.015,
            timeout=35.0,
            interval=0.05,
            message="реальное выполнение движения до останова",
        )

        stop_result: Dict[str, Any] = {}

        def call_stop() -> None:
            started_stop = time.monotonic()
            try:
                response_stop = httpx.post(
                    f"{api.base_url}/api/v1/motion/stop",
                    json={"reason": "Аварийный сценарий: потеря /joint_states"},
                    timeout=12.0,
                )
                stop_result["status"] = response_stop.status_code
                try:
                    stop_result["body"] = response_stop.json()
                except Exception:
                    stop_result["body"] = {"raw": response_stop.text[:1000]}
            except Exception as exc:  # noqa: BLE001
                stop_result["error"] = repr(exc)
            finally:
                stop_result["elapsed"] = time.monotonic() - started_stop

        stop_thread = threading.Thread(target=call_stop, daemon=True)
        stop_thread.start()
        stopping_seen = harness.wait_until(
            lambda: (
                lambda status: status
                if status.get("state") == "STOPPING"
                or status.get("stop_request_accepted")
                else None
            )(api.motion_status()),
            timeout=5.0,
            interval=0.01,
            message="состояние STOPPING во время останова",
        )
        details["stopping_state"] = stopping_seen.get("state")
        # Прекращаем выдачу /joint_states уже во время останова.
        helper.call("OFF", timeout=10.0)

        fault_status = harness.wait_until(
            lambda: (
                lambda status: status
                if status.get("state") == "FAULT" and status.get("fault_active") is True
                else None
            )(api.motion_status()),
            timeout=12.0,
            interval=0.02,
            message="FAULT после прекращения /joint_states во время останова",
        )
        stop_thread.join(timeout=15.0)
        timed_out = stop_thread.is_alive()
        assert not timed_out, "HTTP-запрос останова завис после потери /joint_states"
        assert "error" not in stop_result, (
            f"HTTP-запрос останова не завершился явным ответом: {stop_result}"
        )
        stop_body = stop_result.get("body") or {}
        assert not (
            stop_result.get("status") == 200
            and stop_body.get("success") is True
            and stop_body.get("stop_confirmed") is True
        ), f"Останов сообщил ложный успех при потере обратной связи: {stop_result}"

        safety_status = harness.wait_until(
            lambda: (
                lambda status: status
                if status.get("safety_stop_requested") is True
                and status.get("safety_stop_confirmed") is True
                else None
            )(api.motion_status()),
            timeout=10.0,
            interval=0.05,
            message="подтверждение независимого защитного останова",
        )
        assert fault_status.get("stop_confirmed") is False, fault_status
        assert fault_status.get("fault_code") in (
            "FEEDBACK_STALE",
            "STOP_TIMEOUT",
            "BRAKING_TIMEOUT",
        ), fault_status
        fault_message = str(
            fault_status.get("fault_message") or fault_status.get("message") or ""
        )
        assert CYRILLIC.search(fault_message), (
            f"Причина FAULT не на русском: {fault_message!r}"
        )
        assert safety_status.get("safety_stop_requested") is True, safety_status
        assert safety_status.get("safety_stop_confirmed") is True, safety_status

        # В FAULT новые цели не принимаются и не увеличивают счётчик команд приводу.
        command_count = int(api.motion_status().get("drive_command_count", 0))
        new_motion = api.post(
            "/api/v1/motion/joints",
            {
                "joints": _offset_target(api.joints(), 0.05),
                "pipeline": "pilz",
                "planner": "PTP",
                "velocity_scale": 0.2,
                "acceleration_scale": 0.1,
                "mode": "plan_and_execute",
            },
            timeout=15.0,
        )
        new_task_state = ""
        if new_motion.status_code == 202:
            accepted_new = new_motion.json()
            task = api.wait_task(
                str(accepted_new["task_id"]),
                timeout=15.0,
                states=("failed", "canceled", "succeeded"),
            )
            new_task_state = str(task.get("state", ""))
            assert new_task_state in ("failed", "canceled"), (
                f"Новая цель в FAULT не отклонена: {task}"
            )
        else:
            assert new_motion.status_code >= 400, new_motion.text
            new_body = new_motion.json()
            assert new_body.get("success") is False, new_body
            new_task_state = str(new_body.get("error", {}).get("code", "rejected"))

        # Наблюдаем окно стабильности счётчика команд приводу по таймауту.
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            current = int(api.motion_status().get("drive_command_count", 0))
            assert current <= command_count, (
                f"После FAULT выданы новые команды приводу: {command_count} -> {current}"
            )
            time.sleep(0.05)
        after_count = int(api.motion_status().get("drive_command_count", 0))
        no_new_goals = after_count == command_count and new_task_state in (
            "rejected",
            "FAULT_STATE",
            "MOTION_FAULT",
            "failed",
            "canceled",
        )
        assert no_new_goals, (
            f"Появились новые цели после FAULT: count {command_count}->{after_count}, "
            f"new_task={new_task_state}"
        )

        # Трасса с событием отказа/защитного останова сохраняется в артефакты.
        trace_id = str(safety_status.get("trace_id") or fault_status.get("trace_id") or "")
        assert trace_id, "Motion Manager не выдал trace_id аварийного сценария"
        tmp_dir = Path(launch.env["TMPDIR"])
        trace_path = tmp_dir / "iiwa_motion_traces" / f"{trace_id}.jsonl"

        def trace_ready() -> bool:
            if not trace_path.is_file() or trace_path.stat().st_size == 0:
                return False
            text = trace_path.read_text(encoding="utf-8", errors="replace")
            return "fault" in text and ("safety_stop" in text or "trace_end" in text)

        harness.wait_until(
            trace_ready,
            timeout=8.0,
            interval=0.1,
            message=f"запись трассы аварийного сценария {trace_id}",
        )
        copied = harness.copy_trace(artifacts, tmp_dir, trace_id)
        assert copied is not None and copied.is_file(), "Трасса не скопирована в артефакты"

        duration = time.monotonic() - started
        details.update(
            {
                "fault_state": fault_status.get("state"),
                "fault_active": fault_status.get("fault_active"),
                "fault_code": fault_status.get("fault_code"),
                "fault_message": fault_message,
                "stop_confirmed": fault_status.get("stop_confirmed"),
                "safety_stop_requested": safety_status.get("safety_stop_requested"),
                "safety_stop_confirmed": safety_status.get("safety_stop_confirmed"),
                "timed_out": timed_out,
                "stop_http_status": stop_result.get("status"),
                "stop_http_elapsed": stop_result.get("elapsed"),
                "new_task_state": new_task_state,
                "drive_commands_before": command_count,
                "drive_commands_after": after_count,
                "drive_commands_after_fault": after_count - command_count,
                "no_new_goals": no_new_goals,
                "duration_seconds": round(duration, 3),
                "trace_id": trace_id,
                "trace_file": copied.name,
            }
        )
        harness.save_contribution(
            artifacts,
            "emergency",
            {
                "source": "tests/system/test_emergency_feedback_loss.py",
                "algorithms": [],
                "stop_scenarios": [
                    {
                        "id": "feedback_loss_fault",
                        "success": True,
                        "details": details,
                    }
                ],
                "checks": {"emergency": details},
            },
        )
    except BaseException as exc:
        diagnostics = {
            "error": repr(exc),
            "details": details,
            "duration_seconds": round(time.monotonic() - started, 3),
        }
        target = artifacts / "failure_frames" / "emergency-diagnostics.json"
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(
            json.dumps(diagnostics, ensure_ascii=False, indent=2), encoding="utf-8"
        )
        try:
            (artifacts / "failure_frames" / "emergency-diagnostics.txt").write_text(
                f"Ошибка аварийного сценария: {exc}\n", encoding="utf-8"
            )
        except Exception:
            pass
        raise
    finally:
        if stop_thread is not None and stop_thread.is_alive():
            stop_thread.join(timeout=0.5)
        if helper is not None:
            try:
                helper.call("ON", timeout=5.0)
            except Exception:
                pass
        try:
            api.post(
                "/api/v1/motion/reset",
                {"reason": "Завершение аварийного сценария"},
                timeout=15.0,
            )
        except Exception:
            pass
        if helper is not None:
            helper.close()
        api.close()
        remaining = launch.stop()
    assert not remaining, f"После аварийного сценария остались процессы: {remaining}"
    assert harness.wait_port_free("127.0.0.1", api_port, timeout=5.0), (
        f"Порт API {api_port} не освобождён после аварийного сценария"
    )
