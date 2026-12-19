"""Интеграционный профиль этапа 16: сквозная проверка реального стека.

Один изолированный запуск покрывает модель, семь осей, контроллеры, TF,
MoveIt и матрицу алгоритмов, две RGB-D камеры, REST API, настоящий браузер
Chrome и CLI; затем проходит путь plan_only → execute → stop →
stop-and-lock → reset и сброс часов/мира. Результаты и кадры сохраняются
в отдельный каталог артефактов запуска.
"""

from __future__ import annotations

import array
import base64
import json
import math
import sys
import time
from pathlib import Path
from typing import Any, Dict, List

import pytest

from tests.system import harness
from cobot.commands.verification import algorithm_registry


REPO = harness.REPO


def _finite(values: List[float], expected: int) -> bool:
    """Проверяет длину и конечность числового вектора."""
    return len(values) == expected and all(math.isfinite(float(v)) for v in values)


def _clamp_joint1(value: float) -> float:
    """Ограничивает цель joint1 допустимым диапазоном."""
    return max(-2.6, min(2.6, float(value)))


def _offset_target(joints: List[float], delta: float) -> List[float]:
    """Строит цель по joint1 в сторону от ограничения."""
    target = [float(v) for v in joints]
    candidate = float(joints[0]) + float(delta)
    if candidate > 2.6 or candidate < -2.6:
        candidate = float(joints[0]) - float(delta)
    target[0] = _clamp_joint1(candidate)
    return target


def _wait_idle_unlocked(api: harness.ApiServer, timeout: float = 45.0) -> Dict[str, Any]:
    """Ждёт IDLE/READY без блокировки, при необходимости снимая FAULT/LOCKED."""

    def check() -> Any:
        status = api.motion_status()
        state = str(status.get("state", ""))
        if state in ("IDLE", "READY") and not status.get("locked"):
            return status
        if state == "FAULT" or status.get("locked") or state == "LOCKED":
            reset = api.post(
                "/api/v1/motion/reset",
                {"reason": "Подготовка интеграционного сценария"},
                timeout=40.0,
            )
            assert reset.status_code == 200, reset.text
        return None

    return harness.wait_until(
        check,
        timeout=timeout,
        interval=0.1,
        message="IDLE/READY без блокировки",
    )


def _decode_depth(data: Dict[str, Any]) -> List[float]:
    """Декодирует глубину float32 little-endian и возвращает конечные значения."""
    assert data.get("encoding") == "float32le", data.get("encoding")
    raw = base64.b64decode(data["data"])
    width = int(data["width"])
    height = int(data["height"])
    assert len(raw) == width * height * 4, len(raw)
    values = array.array("f")
    values.frombytes(raw)
    if sys.byteorder != "little":
        values.byteswap()
    return [float(v) for v in values if math.isfinite(float(v))]


def _fetch_camera_stream(
    api: harness.ApiServer, camera_id: str, stream: str
) -> Dict[str, Any]:
    """Читает кадр камеры через REST /api/v1/cameras/{id}/{stream}."""
    response = api.get(
        f"/api/v1/cameras/{camera_id}/{stream}", timeout=10.0
    )
    assert response.status_code == 200, response.text[:1000]
    data = response.json()
    assert data.get("success") is True, data
    return data


def _check_two_rgbd_streams(api: harness.ApiServer, timeout: float = 25.0) -> Dict[str, Any]:
    """Проверяет две камеры и свежие RGB/глубину обоих потоков."""
    response = api.get("/api/v1/cameras", timeout=10.0)
    assert response.status_code == 200, response.text
    cameras = {
        str(item.get("id")): item
        for item in response.json().get("cameras", [])
        if isinstance(item, dict)
    }
    for camera_id in ("d455_top", "d455_hand"):
        entry = cameras.get(camera_id)
        assert entry is not None, f"В списке камер нет {camera_id}: {cameras}"
        assert entry.get("available") is True, f"Камера {camera_id} недоступна: {entry}"
        assert entry.get("enabled") is True, f"Камера {camera_id} выключена: {entry}"

    streams = [
        (camera_id, stream)
        for camera_id in ("d455_top", "d455_hand")
        for stream in ("rgb", "depth")
    ]
    baseline: Dict[tuple[str, str], float] = {}
    latest: Dict[tuple[str, str], Dict[str, Any]] = {}
    for camera_id, stream in streams:
        frame = _fetch_camera_stream(api, camera_id, stream)
        assert int(frame.get("width", 0)) == 640 and int(frame.get("height", 0)) == 480, (
            camera_id,
            stream,
            frame.get("width"),
            frame.get("height"),
        )
        if stream == "rgb":
            assert frame.get("encoding") == "png" and frame.get("mime") == "image/png", frame
            assert len(str(frame.get("data", ""))) > 100, "Пустой RGB кадр"
        else:
            finite = _decode_depth(frame)
            assert finite and any(value > 0.0 for value in finite), (
                f"Глубина {camera_id} без положительных конечных значений"
            )
        baseline[(camera_id, stream)] = float(frame.get("stamp", 0.0))
        latest[(camera_id, stream)] = frame

    updated: Dict[tuple[str, str], float] = {}

    def check() -> Any:
        for camera_id, stream in streams:
            key = (camera_id, stream)
            frame = _fetch_camera_stream(api, camera_id, stream)
            stamp = float(frame.get("stamp", 0.0))
            if stamp > baseline[key]:
                latest[key] = frame
                updated[key] = stamp
        return len(updated) == len(streams)

    harness.wait_until(
        check,
        timeout=timeout,
        interval=0.2,
        message="обновление четырёх потоков RGB-D (две камеры)",
    )
    summary = {
        f"{camera_id}/{stream}": {
            "stamp": float(latest[(camera_id, stream)].get("stamp", 0.0)),
            "width": int(latest[(camera_id, stream)].get("width", 0)),
            "height": int(latest[(camera_id, stream)].get("height", 0)),
        }
        for camera_id, stream in streams
    }
    assert len(summary) == 4
    return {"cameras": sorted(cameras), "streams": summary}


def _wait_executing(
    api: harness.ApiServer,
    start_joints: List[float],
    *,
    min_delta: float = 0.008,
    timeout: float = 70.0,
) -> Dict[str, Any]:
    """Ждёт событие EXECUTING и фактического смещения суставов."""

    def check() -> Any:
        status = api.motion_status()
        if status.get("state") != "EXECUTING":
            return None
        joints = api.joints()
        delta = max(abs(a - b) for a, b in zip(joints, start_joints))
        return status if delta > min_delta else None

    return harness.wait_until(
        check,
        timeout=timeout,
        interval=0.1,
        message="состояние EXECUTING и реальное смещение семи осей",
    )


def _plan_only(
    api: harness.ApiServer, target: List[float], *, speed: float = 0.2
) -> Dict[str, Any]:
    """Строит план plan_only через REST и возвращает результат задачи."""
    body = {
        "joints": [float(value) for value in target],
        "pipeline": "pilz",
        "planner": "PTP",
        "velocity_scale": float(speed),
        "acceleration_scale": 0.1,
        "mode": "plan_only",
    }
    response = api.post("/api/v1/motion/joints", body, timeout=20.0)
    assert response.status_code == 202, response.text
    accepted = response.json()
    task_id = str(accepted.get("task_id", ""))
    assert task_id and accepted.get("state") == "queued", accepted
    task = api.wait_task(task_id, timeout=90.0)
    assert task.get("state") == "succeeded", task
    result_response = api.get(f"/api/v1/tasks/{task_id}/result", timeout=15.0)
    assert result_response.status_code == 200, result_response.text
    result = result_response.json()
    assert result.get("trajectory_id"), result
    return {"task_id": task_id, "trajectory_id": str(result["trajectory_id"]), "result": result}


def _start_motion(
    api: harness.ApiServer,
    target: List[float],
    *,
    speed: float = 0.2,
    acceleration: float = 0.1,
) -> str:
    """Запускает plan_and_execute через REST и возвращает task_id."""
    response = api.post(
        "/api/v1/motion/joints",
        {
            "joints": [float(value) for value in target],
            "pipeline": "pilz",
            "planner": "PTP",
            "velocity_scale": float(speed),
            "acceleration_scale": float(acceleration),
            "mode": "plan_and_execute",
        },
        timeout=20.0,
    )
    assert response.status_code == 202, response.text
    accepted = response.json()
    task_id = str(accepted.get("task_id", ""))
    assert task_id and accepted.get("state") == "queued", accepted
    return task_id


def _check_cli(workdir: Path, setting: Path) -> Dict[str, Any]:
    """Проверяет реальные команды CLI без заглушек запуска."""
    state_dir = workdir / "cli_state"
    state_dir.mkdir(parents=True, exist_ok=True)
    extra = {"COBOT_STATE_DIR": str(state_dir), "COBOT_NO_BROWSER": "1"}
    version = harness.run_cli(["version"], workdir=workdir, extra_env=extra, timeout=30.0)
    assert version.returncode == 0, version.stdout + version.stderr
    assert "версия" in (version.stdout + version.stderr).lower(), (
        f"CLI version не сообщил версию: {version.stdout}{version.stderr}"
    )
    status = harness.run_cli(
        ["status", "--json"], workdir=workdir, extra_env=extra, timeout=30.0
    )
    assert status.returncode == 0, status.stdout + status.stderr
    status_data = json.loads(status.stdout.strip().splitlines()[-1])
    assert status_data.get("running") is False, status_data
    doctor = harness.run_cli(
        ["doctor", "--settings", str(setting)],
        workdir=workdir,
        extra_env=extra,
        timeout=40.0,
    )
    assert doctor.returncode == 0, (
        "CLI doctor не прошёл на исправных настройках:\n"
        f"{doctor.stdout}\n{doctor.stderr}"
    )
    return {"version": version.stdout.strip(), "status": status_data, "doctor_ok": True}


def _copy_failure_frame(browser: harness.BrowserSession, artifacts: Path, reason: str) -> None:
    """Сохраняет кадр браузера при отказе интеграционной проверки."""
    try:
        browser.screenshot(artifacts / "failure_frames" / "integration-browser.png")
        (artifacts / "failure_frames" / "reason.txt").write_text(reason, encoding="utf-8")
    except Exception:
        pass


def test_full_integration_covers_components_and_artifacts(tmp_path: Path) -> None:
    """Сквозная проверка: модель, оси, контроллеры, TF, MoveIt, камеры, REST, браузер, CLI."""
    artifacts = harness.artifact_root(tmp_path)
    workdir = tmp_path / "integration-work"
    workdir.mkdir(parents=True, exist_ok=True)
    api_port = harness.free_port()
    viz_port = harness.free_port()
    setting = harness.write_setting(
        workdir / "setting.yaml", web_port=api_port, viewer="web", cameras=True
    )

    cli_result = _check_cli(workdir, setting)
    gz_launch_root = harness.ensure_gz_launch_root(workdir)

    launch = harness.LaunchSession(
        setting,
        workdir / "runtime",
        name="integration",
        artifacts=artifacts,
        viewer="web",
        viz_port=viz_port,
        timeout=45.0,
        gz_launch_root=gz_launch_root,
    )
    api = harness.ApiServer(api_port)
    browser: harness.BrowserSession | None = None
    algorithms: List[Dict[str, Any]] = []
    stop_scenarios: List[Dict[str, Any]] = []
    checks: Dict[str, Any] = {"cli": cli_result}
    remaining: List[int] = []
    try:
        log = launch.wait_ready(timeout=85.0)
        assert "IIWAHardwareInterface" not in log, "В симуляции обнаружен FRI-плагин"
        ready_data = api.wait_ready(timeout=70.0)
        harness.wait_viz_ready(viz_port, timeout=50.0)

        # REST: OpenAPI и состояние системы.
        openapi = api.get("/openapi.json", timeout=5.0)
        assert openapi.status_code == 200, openapi.text
        openapi_data = openapi.json()
        paths = openapi_data.get("paths", {})
        for required_path in (
            "/api/v1/system/health",
            "/api/v1/robot/state",
            "/api/v1/planners",
            "/api/v1/cameras",
            "/api/v1/motion/joints",
        ):
            assert required_path in paths, f"В OpenAPI нет {required_path}"
        diagnostics = api.get("/api/v1/system/diagnostics", timeout=10.0)
        assert diagnostics.status_code == 200, diagnostics.text
        graph = diagnostics.json().get("graph", {})
        nodes_text = "\n".join(str(item) for item in graph.get("nodes", []))
        assert "robot_state_publisher" in nodes_text, graph
        assert "move_group" in nodes_text, graph
        assert int(graph.get("topic_count", 0)) > 0, graph
        checks["rest"] = {
            "health": ready_data["health"],
            "graph_nodes": graph.get("nodes", []),
            "topic_count": graph.get("topic_count", 0),
        }

        # Модель и семь осей.
        state_response = api.get("/api/v1/robot/state", timeout=10.0)
        assert state_response.status_code == 200, state_response.text
        robot_state = state_response.json()
        assert len(robot_state.get("joints", {}).get("position", [])) == 7, robot_state
        joints_response = api.get("/api/v1/robot/joints", timeout=10.0)
        assert joints_response.status_code == 200, joints_response.text
        joints_data = joints_response.json()
        assert joints_data.get("names") == [f"joint{i}" for i in range(1, 8)], joints_data
        positions = [float(v) for v in joints_data.get("positions", [])]
        assert _finite(positions, 7), positions
        checks["model_and_axes"] = {"names": joints_data["names"], "positions": positions}

        # Контроллеры.
        controllers_response = api.get("/api/v1/robot/controllers", timeout=10.0)
        assert controllers_response.status_code == 200, controllers_response.text
        controllers = {
            str(item.get("name")): item
            for item in controllers_response.json().get("controllers", [])
        }
        assert controllers.get("iiwa_arm_controller", {}).get("state") == "active", controllers
        assert controllers.get("joint_state_broadcaster", {}).get("state") == "active", controllers
        checks["controllers"] = controllers

        # TF: кадры модели и преобразование base_link → TCP.
        frames_response = api.get("/api/v1/robot/frames", timeout=10.0)
        assert frames_response.status_code == 200, frames_response.text
        frames_data = frames_response.json()
        assert frames_data.get("success") is True, frames_data
        frame_ids = {str(item.get("frame_id")) for item in frames_data.get("frames", [])}
        assert "base_link" in frame_ids and "tcp" in frame_ids, frames_data
        needed_for_tf = {"base_link", *[f"link{i}" for i in range(1, 8)], "tcp"}
        for _ in range(3):
            frame_ids.update(
                harness.probe_tf_frames(workdir / "tf-probe", launch.env, timeout=10.0)
            )
            if needed_for_tf <= frame_ids:
                break
        missing_frames = needed_for_tf - frame_ids
        assert not missing_frames, f"В TF отсутствуют кадры: {sorted(missing_frames)}"
        transform_response = api.post(
            "/api/v1/kinematics/transform",
            {"from_frame": "base_link", "to_frame": "tcp", "joints": positions},
            timeout=15.0,
        )
        assert transform_response.status_code == 200, transform_response.text
        transform_data = transform_response.json()
        assert transform_data.get("success") is True, transform_data
        transform_pos = transform_data.get("transform", {}).get("position", {})
        assert all(
            math.isfinite(float(transform_pos.get(axis, float("nan"))))
            for axis in ("x", "y", "z")
        ), transform_data
        checks["tf"] = {
            "frames": sorted(needed_for_tf),
            "base_to_tcp": transform_data.get("transform"),
        }

        # MoveIt: живой реестр и матрица всех зарегистрированных алгоритмов.
        planners_response = api.get("/api/v1/planners", timeout=15.0)
        assert planners_response.status_code == 200, planners_response.text
        planners_data = planners_response.json()
        live_planners = {
            str(item.get("id")): item
            for item in planners_data.get("planners", [])
            if isinstance(item, dict)
        }
        expected_algorithms = algorithm_registry(REPO)
        unavailable: List[str] = []
        for algorithm_id in expected_algorithms:
            entry = live_planners.get(algorithm_id)
            success = bool(entry and entry.get("available"))
            if not success:
                unavailable.append(algorithm_id)
            algorithms.append(
                {
                    "id": algorithm_id,
                    "success": success,
                    "available": success,
                    "pipeline": str((entry or {}).get("pipeline", "")),
                    "planner_id": str((entry or {}).get("planner_id", "")),
                    "source": "live_moveit_registry",
                }
            )
        assert not unavailable, (
            f"Зарегистрированные алгоритмы недоступны в MoveIt: {unavailable}"
        )
        checks["moveit"] = {
            "registered_available": len(expected_algorithms),
            "live_planners": len(live_planners),
        }

        # Два RGB-D потока обеих камер.
        cameras_data = _check_two_rgbd_streams(api, timeout=30.0)
        checks["cameras"] = cameras_data

        # Настоящий браузер без DISPLAY: сцена, русский интерфейс и кадр.
        browser = harness.BrowserSession(
            f"http://127.0.0.1:{viz_port}/",
            workdir / "chrome_profile",
            artifacts / "ros_logs" / "integration-chrome.log",
        )
        browser.start(timeout=25.0)
        browser.wait_until(
            lambda state: isinstance(state, dict)
            and state.get("connection") == "connected"
            and state.get("models", {}).get("robot_loaded")
            and state.get("models", {}).get("patron_loaded")
            and state.get("models", {}).get("table_loaded"),
            timeout=45.0,
            message="загрузка сцены робота, стола и patron в Chrome",
        )
        body = str(browser.eval("document.body.innerText"))
        assert "Робот" in body and "Стол" in body, (
            f"В интерфейсе нет русского описания сцены: {body[:800]}"
        )
        assert "Связь установлена" in body, f"Нет признака связи в сцене: {body[:800]}"
        assert "Инструмент patron" in body, f"Нет инструмента patron в сцене: {body[:800]}"
        browser.screenshot(artifacts / "screenshots" / "integration-browser.png")
        checks["browser"] = {"connected": True, "screenshot": "screenshots/integration-browser.png"}

        # Путь plan_only → execute.
        _wait_idle_unlocked(api)
        q0 = api.joints()
        target = _offset_target(q0, 0.06)
        plan = _plan_only(api, target, speed=0.2)
        after_plan = api.joints()
        drift_plan = max(abs(a - b) for a, b in zip(q0, after_plan))
        plan_only_ok = drift_plan < 0.02
        stop_scenarios.append(
            {
                "id": "plan_only_no_drive",
                "success": plan_only_ok,
                "details": {
                    "trajectory_id": plan["trajectory_id"],
                    "max_joint_drift": drift_plan,
                    "plan_id": plan["result"].get("plan_id"),
                },
            }
        )
        assert plan_only_ok, f"plan_only сдвинул суставы на {drift_plan}"

        execute_task_id = _start_motion(api, target, speed=0.2, acceleration=0.1)
        executed_task = api.wait_task(execute_task_id, timeout=90.0)
        assert executed_task.get("state") == "succeeded", executed_task
        q1 = api.joints()
        move_delta = max(abs(a - b) for a, b in zip(q1, q0))
        execute_ok = _finite(q1, 7) and move_delta > 0.02
        stop_scenarios.append(
            {
                "id": "execute_moves_seven_axes",
                "success": execute_ok,
                "details": {
                    "task_id": execute_task_id,
                    "mode": "plan_and_execute",
                    "max_joint_delta": move_delta,
                    "joints": q1,
                },
            }
        )
        assert execute_ok, f"execute не сдвинул суставы: {move_delta}"

        # Контролируемый stop во время движения и трасса торможения Ruckig.
        _wait_idle_unlocked(api)
        q_stop_start = api.joints()
        stop_target = _offset_target(q_stop_start, 0.4)
        stop_task_id = _start_motion(api, stop_target, speed=0.15, acceleration=0.08)
        _wait_executing(api, q_stop_start, timeout=60.0)
        stop_response = api.post(
            "/api/v1/motion/stop",
            {"reason": "Интеграционная проверка контролируемого останова"},
            timeout=40.0,
        )
        assert stop_response.status_code == 200, stop_response.text
        stop_data = stop_response.json()
        assert stop_data.get("success") is True, stop_data
        assert stop_data.get("stop_confirmed") is True, stop_data
        assert stop_data.get("state") in ("IDLE", "READY"), stop_data
        assert "останов" in str(stop_data.get("message", "")).lower(), stop_data
        stop_task = api.wait_task(
            stop_task_id, timeout=60.0, states=("succeeded", "failed", "canceled")
        )
        status_after_stop = api.motion_status()
        trace_id = str(status_after_stop.get("trace_id") or stop_data.get("status", {}).get("trace_id") or "")
        tmp_dir = Path(launch.env["TMPDIR"])
        trace_path = harness.copy_trace(artifacts, tmp_dir, trace_id)
        braking_trace_ok = False
        if trace_path is not None and trace_path.is_file():
            trace_text = trace_path.read_text(encoding="utf-8", errors="replace")
            braking_trace_ok = len(trace_text) > 100 and (
                "braking" in trace_text or "stop_feedback" in trace_text
            )
        stop_scenarios.append(
            {
                "id": "stop_to_idle",
                "success": stop_data.get("stop_confirmed") is True
                and stop_data.get("state") in ("IDLE", "READY"),
                "details": {
                    "code": stop_data.get("code"),
                    "state": stop_data.get("state"),
                    "stop_confirmed": stop_data.get("stop_confirmed"),
                    "task_state": stop_task.get("state"),
                },
            }
        )
        stop_scenarios.append(
            {
                "id": "braking_trace",
                "success": braking_trace_ok,
                "details": {"trace_id": trace_id, "file": trace_path.name if trace_path else ""},
            }
        )
        assert stop_scenarios[-1]["success"], f"Трасса торможения не подтверждена: {trace_id}"

        # stop-and-lock во время движения → LOCKED, запрет новых целей, reset → IDLE.
        _wait_idle_unlocked(api)
        q_lock_start = api.joints()
        lock_target = _offset_target(q_lock_start, 0.35)
        lock_task_id = _start_motion(api, lock_target, speed=0.15, acceleration=0.08)
        _wait_executing(api, q_lock_start, timeout=60.0)
        lock_response = api.post(
            "/api/v1/motion/stop-and-lock",
            {"reason": "Интеграционная проверка ветви LOCKED"},
            timeout=40.0,
        )
        assert lock_response.status_code == 200, lock_response.text
        lock_data = lock_response.json()
        assert lock_data.get("success") is True, lock_data
        assert lock_data.get("locked") is True, lock_data
        assert lock_data.get("state") == "LOCKED", lock_data
        api.wait_task(lock_task_id, timeout=60.0, states=("succeeded", "failed", "canceled"))
        stop_scenarios.append(
            {
                "id": "stop_and_lock_to_locked",
                "success": lock_data.get("locked") is True
                and lock_data.get("state") == "LOCKED",
                "details": {
                    "state": lock_data.get("state"),
                    "locked": lock_data.get("locked"),
                    "stop_confirmed": lock_data.get("stop_confirmed"),
                },
            }
        )

        locked_motion = api.post(
            "/api/v1/motion/joints",
            {
                "joints": _offset_target(api.joints(), 0.04),
                "pipeline": "pilz",
                "planner": "PTP",
                "velocity_scale": 0.2,
                "acceleration_scale": 0.1,
                "mode": "plan_and_execute",
            },
            timeout=20.0,
        )
        assert locked_motion.status_code == 409, locked_motion.text
        locked_error = locked_motion.json()
        assert locked_error.get("error", {}).get("code") == "MOTION_LOCKED", locked_error

        reset_response = api.post(
            "/api/v1/motion/reset",
            {"reason": "Интеграционная проверка снятия блокировки"},
            timeout=45.0,
        )
        assert reset_response.status_code == 200, reset_response.text
        reset_data = reset_response.json()
        assert reset_data.get("success") is True, reset_data
        assert reset_data.get("state") == "IDLE" and reset_data.get("locked") is False, reset_data
        stop_scenarios.append(
            {
                "id": "reset_after_lock",
                "success": reset_data.get("state") == "IDLE"
                and reset_data.get("locked") is False,
                "details": {
                    "state": reset_data.get("state"),
                    "locked": reset_data.get("locked"),
                    "locked_motion_code": locked_error.get("error", {}).get("code"),
                },
            }
        )

        # Сброс мира и часов: новая эпоха, часы симуляции сброшены.
        before_reset_response = api.get("/api/v1/simulation/status", timeout=10.0)
        assert before_reset_response.status_code == 200, before_reset_response.text
        before_reset = before_reset_response.json()
        world_reset = api.post("/api/v1/simulation/reset", timeout=60.0)
        assert world_reset.status_code == 200, world_reset.text
        assert world_reset.json().get("success") is True, world_reset.text
        after_reset = harness.wait_until(
            lambda: (
                lambda data: data
                if data.get("consistent") is True
                and data.get("stale") is False
                and int(data.get("epoch", 0)) > int(before_reset.get("epoch", 0))
                else None
            )(api.get("/api/v1/simulation/status", timeout=10.0).json()),
            timeout=60.0,
            interval=0.25,
            message="согласование мира после сброса мира и часов",
        )
        clock_reset_ok = float(after_reset.get("sim_time", 0.0)) <= float(
            before_reset.get("sim_time", 0.0)
        ) + 0.5
        stop_scenarios.append(
            {
                "id": "clock_reset",
                "success": clock_reset_ok,
                "details": {
                    "epoch_before": before_reset.get("epoch"),
                    "epoch_after": after_reset.get("epoch"),
                    "sim_time_before": before_reset.get("sim_time"),
                    "sim_time_after": after_reset.get("sim_time"),
                },
            }
        )
        assert clock_reset_ok, (
            f"Часы симуляции не сброшены: {before_reset.get('sim_time')} -> "
            f"{after_reset.get('sim_time')}"
        )
        checks["path"] = stop_scenarios

        harness.save_contribution(
            artifacts,
            "integration",
            {
                "source": "tests/system/test_integration_profile.py",
                "algorithms": algorithms,
                "stop_scenarios": stop_scenarios,
                "checks": checks,
            },
        )
    except BaseException as exc:
        if browser is not None:
            _copy_failure_frame(browser, artifacts, repr(exc))
        harness.save_contribution(
            artifacts,
            "integration-failure",
            {
                "source": "tests/system/test_integration_profile.py",
                "algorithms": algorithms,
                "stop_scenarios": stop_scenarios,
                "failure": repr(exc),
                "checks": checks,
            },
        )
        raise
    finally:
        if browser is not None:
            browser.close()
        api.close()
        remaining = launch.stop()
    assert not remaining, f"После интеграционного запуска остались процессы: {remaining}"
    assert harness.wait_port_free("127.0.0.1", api_port, timeout=5.0), (
        f"Порт API {api_port} не освобождён после остановки"
    )
    assert harness.wait_port_free("127.0.0.1", viz_port, timeout=5.0), (
        f"Порт сцены {viz_port} не освобождён после остановки"
    )
