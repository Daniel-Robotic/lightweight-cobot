"""Контрактные тесты REST /api/v1/benchmarks и совместимости задач."""

from __future__ import annotations

import hashlib
import io
import json
import zipfile
from types import SimpleNamespace

import pytest
from fastapi.testclient import TestClient

from iiwa_msgs.msg import BenchmarkMetrics, BenchmarkRun, BenchmarkSeries
from iiwa_web.main import create_app


def _time_msg() -> SimpleNamespace:
    return SimpleNamespace(sec=0, nanosec=0)


def _task_message(task_id="task_1", state="DONE", result=None, code="OK", message="Готово"):
    return SimpleNamespace(
        task_id=task_id,
        state=state,
        code=code,
        message=message,
        cancel_requested=False,
        plan_id="",
        trajectory_id="",
        target_type="benchmark",
        mode="benchmark",
        source="web",
        created_at=_time_msg(),
        updated_at=_time_msg(),
        result_json=json.dumps(result or {}, ensure_ascii=False),
    )


def _status_message():
    return SimpleNamespace(
        state="IDLE",
        locked=False,
        stop_confirmed=False,
        fault_message="",
        stop_phase="",
        in_simulation=True,
        consistent=True,
        stale=False,
        bridge_state="ok",
        revision=1,
        epoch=0,
        paused=False,
        stepping=False,
        speed_factor=1.0,
        sim_time=0.0,
        world_name="world",
        planning_frame="world",
        code="OK",
        message="",
        object_count=0,
    )


def _series_msg(series_id: str):
    series = BenchmarkSeries()
    series.series_id = series_id
    series.group_name = "iiwa_arm"
    series.pose_link = "tcp"
    series.goal.type = "joints"
    series.selected_planners = []
    series.seed_names = []
    series.start_joints = []
    series.created_at.sec = 1
    series.created_at.nanosec = 0
    series.summary_json = json.dumps({"total_runs": 1, "success_count": 1, "metrics": {}})
    run = BenchmarkRun()
    run.series_id = series_id
    run.index = 0
    run.planner = "ompl/RRTConnect"
    run.pipeline = "ompl"
    run.planner_id = "RRTConnect"
    run.outcome = "SUCCESS"
    run.code = "OK"
    run.metrics = BenchmarkMetrics()
    run.metrics.available = True
    series.runs = [run]
    return series


def _client_with(monkeypatch, handler):
    calls = []

    def fake_call_ros(srv_type, srv_name, request, timeout=5.0, wait_timeout=None):
        calls.append((srv_name, request, srv_type))
        return handler(srv_name, request, srv_type)

    import iiwa_web.api_common as api_common
    import iiwa_web.routers.benchmarks as benchmarks_router
    import iiwa_web.routers.tasks as tasks_router

    monkeypatch.setattr(api_common, "call_ros", fake_call_ros)
    monkeypatch.setattr(benchmarks_router, "call_ros", fake_call_ros)
    monkeypatch.setattr(tasks_router, "call_ros", fake_call_ros)
    monkeypatch.setattr(
        benchmarks_router,
        "validate_planner_ids",
        lambda values: [str(item).strip() for item in values],
    )
    app = create_app()
    return TestClient(app), calls


def test_api_openapi_route_order_units_examples_and_russian_field_errors(monkeypatch):
    def handler(srv_name, request, srv_type):
        if srv_name == "/planning/experiment/command":
            if request.operation == "parameters":
                return SimpleNamespace(
                    success=True, code="OK", message="Каталог получен",
                    result_json=json.dumps(
                        {
                            "success": True,
                            "pipeline": "ompl",
                            "planner_id": "RRTConnect",
                            "version": "1.7.0",
                            "available": True,
                            "parameters": {
                                "range": {
                                    "name": "range", "type": "float", "unit": "",
                                    "supported": True,
                                    "range": {"min": 0.0, "max": None, "exclusive_min": False},
                                    "dependencies": [],
                                    "verification": "проверка значения planner_config",
                                }
                            },
                        },
                        ensure_ascii=False,
                    ),
                )
            if request.operation == "validate":
                return SimpleNamespace(
                    success=False, code="FRAME_REQUIRED", message="Не задан frame_id",
                    result_json=json.dumps(
                        {"success": False, "code": "FRAME_REQUIRED", "message": "Не задан frame_id", "field": "goal.frame_id"},
                        ensure_ascii=False,
                    ),
                )
        return SimpleNamespace(success=True, code="OK", message="OK", result_json="{}")

    client, calls = _client_with(monkeypatch, handler)
    app = client.app
    openapi = app.openapi()
    paths = set(openapi["paths"])
    expected = {
        "/api/v1/benchmarks/parameters",
        "/api/v1/benchmarks/validate",
        "/api/v1/benchmarks/scenes",
        "/api/v1/benchmarks/scenes/{scene_id}/versions/{version}",
        "/api/v1/benchmarks/scenes/{scene_id}/versions",
        "/api/v1/benchmarks/experiments",
        "/api/v1/benchmarks/experiments/{experiment_id}",
        "/api/v1/benchmarks/experiments/{experiment_id}/repeat",
        "/api/v1/benchmarks/experiments/{experiment_id}/resume",
        "/api/v1/benchmarks/experiments/{experiment_id}/runs",
        "/api/v1/benchmarks/experiments/{experiment_id}/runs/{run_id}",
        "/api/v1/benchmarks/experiments/{experiment_id}/runs/{run_id}/timeseries",
        "/api/v1/benchmarks/experiments/{experiment_id}/runs/{run_id}/visualize",
        "/api/v1/benchmarks/captures",
        "/api/v1/benchmarks/captures/{capture_id}",
        "/api/v1/benchmarks/imports",
        "/api/v1/benchmarks/sources",
        "/api/v1/benchmarks/sources/{source_id}",
        "/api/v1/benchmarks/analyses",
        "/api/v1/benchmarks/analyses/{analysis_id}",
        "/api/v1/benchmarks/analyses/{analysis_id}/tables/{name}",
        "/api/v1/benchmarks/experiments/{experiment_id}/archive",
        "/api/v1/benchmarks/{series_id}/archive",
    }
    assert expected <= paths
    # Статические маршруты объявлены раньше динамического /{series_id}.
    route_paths = [getattr(route, "path", "") for route in app.routes]
    assert route_paths.index("/api/v1/benchmarks/parameters") < route_paths.index(
        "/api/v1/benchmarks/{series_id}"
    )
    assert route_paths.index("/api/v1/benchmarks/scenes") < route_paths.index(
        "/api/v1/benchmarks/{series_id}"
    )
    assert route_paths.index("/api/v1/benchmarks/experiments") < route_paths.index(
        "/api/v1/benchmarks/{series_id}"
    )
    assert route_paths.index("/api/v1/benchmarks/{series_id}/archive") < route_paths.index(
        "/api/v1/benchmarks/{series_id}"
    )
    # Единицы, примеры и русские описания в автоматически сформированной OpenAPI.
    schemas = openapi["components"]["schemas"]
    experiment_schema = schemas["ExperimentRequestModel"]
    assert "planners" in experiment_schema["properties"]
    assert "example" in experiment_schema or "examples" in experiment_schema
    assert "рад" in experiment_schema["properties"]["repeats"]["description"] or "повторов" in experiment_schema["properties"]["repeats"]["description"]
    assert "метрах" in schemas["PoseInput"]["properties"]["x"]["description"]
    assert "рад" in schemas["PoseInput"]["properties"]["a"]["description"]
    assert "Рад" in schemas["ExperimentTaskModel"]["properties"]["start"]["description"] or "рад" in schemas["ExperimentTaskModel"]["properties"]["start"]["description"]
    assert "PoseInput" in experiment_schema["properties"]["target"]["anyOf"][0]["$ref"]
    # Ошибки Pydantic с русским сообщением и полем frame_id.
    response = client.post(
        "/api/v1/benchmarks/validate",
        json={
            "planners": ["ompl/RRTConnect"],
            "tasks": [{
                "start": [0.0] * 7,
                "goal": {
                    "type": "pose",
                    "target": {"x": 0.4, "y": 0.2, "z": 0.5},
                },
            }],
        },
    )
    assert response.status_code == 422
    text = response.text
    assert "frame_id" in text
    assert any("\u0400" <= ch <= "\u04ff" for ch in text)
    # Каталог параметров доступен без авторизационных требований.
    response = client.get(
        "/api/v1/benchmarks/parameters",
        params={"pipeline": "ompl", "planner_id": "RRTConnect", "version": "1.7.0"},
    )
    assert response.status_code == 200
    data = response.json()
    assert data["pipeline"] == "ompl"
    assert data["parameters"]["range"]["type"] == "float"
    assert "range" in data["parameters"]
    # Отказ сервера с полем дополняется русским указанием поля.
    response = client.post(
        "/api/v1/benchmarks/validate",
        json={"planners": ["ompl/RRTConnect"], "start": [0.0] * 7, "goal_type": "joints", "joints": [0.1] * 7},
    )
    assert response.status_code == 422
    assert response.json()["error"]["code"] == "FRAME_REQUIRED"
    assert "поле" in response.json()["error"]["message"]
    assert "goal.frame_id" in response.json()["error"]["message"]
    assert len(calls) >= 2
    # Новые требования авторизации не добавлены.
    assert "securitySchemes" not in openapi.get("components", {})
    assert not openapi["paths"]["/api/v1/benchmarks/parameters"]["get"].get("security")


def test_api_legacy_run_task_poll_result_read_export_and_defaults(monkeypatch):
    seen_requests = []

    def handler(srv_name, request, srv_type):
        seen_requests.append((srv_name, request))
        if srv_name == "/motion/submit_benchmark":
            return SimpleNamespace(success=True, code="OK", message="Задача в очереди", task_id="bench_task_1", state="queued")
        if srv_name == "/motion/task/get":
            return SimpleNamespace(
                success=True,
                found=True,
                code="OK",
                message="ok",
                task=_task_message(
                    task_id="bench_task_1",
                    state="DONE",
                    result={"task_id": "bench_task_1", "state": "succeeded", "series_id": "series_1", "summary": {"total_runs": 1}},
                ),
                status=_status_message(),
            )
        if srv_name == "/planning/benchmark/get":
            return SimpleNamespace(success=True, code="OK", message="ok", series=_series_msg("series_1"))
        if srv_name == "/planning/benchmark/export":
            if request.format == "json":
                content = json.dumps({"series_id": "series_1", "runs": []})
            else:
                content = "series_id,index\nseries_1,0\n"
            return SimpleNamespace(success=True, code="OK", message="Экспорт выполнен", format=request.format, content=content, path="")
        raise AssertionError(f"Неожиданный сервис: {srv_name}")

    client, calls = _client_with(monkeypatch, handler)
    # Старый запрос без расширений: 202, task_id, прежние поля и значения REST.
    response = client.post(
        "/api/v1/benchmarks/run",
        json={
            "planners": ["ompl/RRTConnect"],
            "goal_type": "joints",
            "joints": [0.1, 0.3, -0.2, 0.4, 0.2, -0.1, 0.0],
        },
    )
    assert response.status_code == 202
    body = response.json()
    assert body == {"task_id": "bench_task_1", "state": "queued"}
    submit = next(req for name, req in seen_requests if name == "/motion/submit_benchmark")
    assert list(submit.planners) == ["ompl/RRTConnect"]
    assert int(submit.repeats) == 1
    assert float(submit.timeout) == 0.0
    assert float(submit.goal.velocity_scaling) == 0.0
    assert float(submit.goal.acceleration_scaling) == 0.0
    assert int(submit.goal.planning_attempts) == 0
    assert float(submit.goal.planning_time) == 0.0
    # Опрос задачи и результат с series_id.
    task_response = client.get("/api/v1/tasks/bench_task_1")
    assert task_response.status_code == 200
    assert task_response.json()["state"] == "succeeded"
    result_response = client.get("/api/v1/tasks/bench_task_1/result")
    assert result_response.status_code == 200
    assert result_response.json()["series_id"] == "series_1"
    # Чтение серии и экспорт JSON/CSV.
    read_response = client.get("/api/v1/benchmarks/series_1")
    assert read_response.status_code == 200
    assert read_response.json()["series"]["series_id"] == "series_1"
    json_response = client.get("/api/v1/benchmarks/series_1/export", params={"format": "json"})
    assert json_response.status_code == 200
    assert json.loads(json_response.json()["content"])["series_id"] == "series_1"
    csv_response = client.get("/api/v1/benchmarks/series_1/export", params={"format": "csv"})
    assert csv_response.status_code == 200
    assert "series_id,index" in csv_response.json()["content"]


def test_api_extended_run_experiments_repeat_resume_quota_and_expired(monkeypatch):
    calls = []

    def handler(srv_name, request, srv_type):
        calls.append((srv_name, request))
        if srv_name == "/motion/submit_experiment":
            payload = json.loads(request.request_json)
            if payload.get("experiment_id") == "quota_exp":
                return SimpleNamespace(success=False, code="QUOTA_EXCEEDED", message="Квота превышена; повторите после освобождения слота")
            if payload.get("preparation_id") == "expired_prep":
                return SimpleNamespace(success=False, code="PREPARATION_EXPIRED", message="Срок подготовки истёк")
            return SimpleNamespace(
                success=True, code="OK", message="Задача эксперимента в очереди",
                task_id="experiment_task_1", state="queued",
            )
        if srv_name == "/motion/task/get":
            return SimpleNamespace(
                success=True, found=True, code="OK", message="ok",
                task=_task_message(
                    "experiment_task_1", state="DONE",
                    result={
                        "task_id": "experiment_task_1", "state": "succeeded",
                        "experiment_id": "exp_1", "series_id": "series_1",
                        "outcomes": {"SUCCESS": 2, "FAILED": 1},
                    },
                ),
                status=_status_message(),
            )
        raise AssertionError(srv_name)

    client, _ = _client_with(monkeypatch, handler)
    # Расширенный /run с задачей и параметрами.
    response = client.post(
        "/api/v1/benchmarks/run",
        json={
            "tasks": [{
                "operation_id": "op",
                "start": [0.0] * 7,
                "goal": {"type": "joints", "joints": [0.1] * 7},
            }],
            "planners": ["ompl/RRTConnect"],
            "repeats": 2,
            "parameters": {"range": 0.1},
        },
    )
    assert response.status_code == 202
    assert response.json()["task_id"] == "experiment_task_1"
    assert response.json()["mode"] == "extended"
    # POST /experiments -> 202.
    experiment_body = {
        "tasks": [{
            "operation_id": "op",
            "start": [0.0] * 7,
            "goal": {"type": "joints", "joints": [0.1] * 7},
        }],
        "planners": ["ompl/RRTConnect"],
        "repeats": 1,
    }
    response = client.post("/api/v1/benchmarks/experiments", json=experiment_body)
    assert response.status_code == 202
    assert response.json()["task_id"] == "experiment_task_1"
    # Повтор с заменами и продолжение -> 202.
    response = client.post(
        "/api/v1/benchmarks/experiments/exp_1/repeat",
        json={"planners": ["ompl/EST"], "repeats": 3},
    )
    assert response.status_code == 202
    response = client.post("/api/v1/benchmarks/experiments/exp_1/resume", json={})
    assert response.status_code == 202
    # Смена условий при продолжении отклоняется локально.
    response = client.post(
        "/api/v1/benchmarks/experiments/exp_1/resume",
        json={"overrides": {"repeats": 2}},
    )
    assert response.status_code == 409
    assert response.json()["error"]["code"] == "CONDITIONS_CHANGE_FORBIDDEN"
    # Просроченная подготовка и превышение квоты дают явные коды.
    response = client.post(
        "/api/v1/benchmarks/experiments",
        json={"preparation_id": "expired_prep"},
    )
    assert response.status_code == 409
    assert response.json()["error"]["code"] == "PREPARATION_EXPIRED"
    response = client.post(
        "/api/v1/benchmarks/experiments",
        json={"preparation_id": "expired_prep", "experiment_id": "quota_exp"},
    )
    assert response.status_code == 429
    assert response.json()["error"]["code"] == "QUOTA_EXCEEDED"
    assert "повторите" in response.json()["error"]["message"]
    # Задачи и результаты того же пакета сохраняют все исходы.
    result = client.get("/api/v1/tasks/experiment_task_1/result")
    assert result.status_code == 200
    assert result.json()["outcomes"] == {"SUCCESS": 2, "FAILED": 1}
    assert result.json()["series_id"] == "series_1"


def test_api_scenes_captures_import_analysis_visualize_listing_and_errors(monkeypatch):
    calls = []

    def handler(srv_name, request, srv_type):
        calls.append((srv_name, request))
        if srv_name == "/planning/experiment/command":
            operation = request.operation
            payload = json.loads(request.request_json or "{}")
            if operation == "scenes":
                return SimpleNamespace(success=True, code="OK", message="ok", result_json=json.dumps({"success": True, "scenes": [], "versions": []}))
            if operation == "save_scene":
                return SimpleNamespace(success=True, code="OK", message="ok", result_json=json.dumps({"success": True, "scene": {"scene_id": "scene_1", "version": "v1"}}))
            if operation == "scene_version":
                return SimpleNamespace(success=True, code="OK", message="ok", result_json=json.dumps({"success": True, "scene_id": payload.get("scene_id"), "version": "v2"}))
            if operation == "get_scene":
                return SimpleNamespace(success=True, code="OK", message="ok", result_json=json.dumps({"success": True, "scene_id": payload.get("scene_id"), "version": payload.get("version"), "missing_resources": []}))
            if operation == "captures_open":
                return SimpleNamespace(success=True, code="OK", message="ok", result_json=json.dumps({"success": True, "capture_id": "cap_1", "active": True}))
            if operation == "captures_list":
                return SimpleNamespace(success=True, code="OK", message="ok", result_json=json.dumps({"success": True, "capture_id": "cap_1", "items": [{"item_id": "item_1", "segment_count": 2}]}))
            if operation == "capture_select":
                if not payload.get("publisher") and payload.get("item_index") is not None and payload.get("capture_id") == "cap_amb":
                    return SimpleNamespace(success=False, code="CAPTURE_PUBLISHER_AMBIGUOUS", message="Несколько издателей", result_json=json.dumps({"success": False, "code": "CAPTURE_PUBLISHER_AMBIGUOUS", "message": "Несколько издателей", "field": "publisher"}))
                return SimpleNamespace(success=True, code="OK", message="ok", result_json=json.dumps({"success": True, "capture_id": payload.get("capture_id"), "source_id": "cap_src_1", "segments": [{"segment_index": 0}, {"segment_index": 1}]}))
            if operation == "captures_close":
                return SimpleNamespace(success=True, code="OK", message="ok", result_json=json.dumps({"success": True, "capture_id": payload.get("capture_id"), "state": "closed"}))
            if operation == "import_source":
                if "bad" in str(payload.get("content")):
                    return SimpleNamespace(success=False, code="INVALID_CSV", message="Файл /home/secret/file.csv содержит ошибку", result_json=json.dumps({"success": False, "code": "INVALID_CSV", "message": "Ошибка строки", "field": "line:3"}))
                return SimpleNamespace(success=True, code="OK", message="ok", result_json=json.dumps({"success": True, "source_id": "src_1", "format": "csv", "has_velocities": False}))
            if operation == "sources_list":
                return SimpleNamespace(success=True, code="OK", message="ok", result_json=json.dumps({"success": True, "items": [{"source_id": "src_1"}], "next_cursor": None}))
            if operation == "get_source":
                return SimpleNamespace(success=True, code="OK", message="ok", result_json=json.dumps({"success": True, "source_id": payload.get("source_id"), "format": "csv", "analysis_scene": {"provided": True}, "origin_scene": {"provided": True}}))
            if operation == "analyze":
                return SimpleNamespace(success=True, code="OK", message="ok", result_json=json.dumps({"success": True, "analysis_id": "ana_1", "immutable": True, "tables": {"summary_mean": [{"metric": "planning_time_s", "n": 3, "mean": 0.06}]}}))
            if operation == "get_analysis":
                return SimpleNamespace(success=True, code="OK", message="ok", result_json=json.dumps({"success": True, "analysis_id": payload.get("analysis_id"), "tables": {}}))
            if operation == "analysis_table":
                if payload.get("format") == "csv":
                    return SimpleNamespace(success=True, code="OK", message="ok", result_json=json.dumps({"success": True, "format": "csv", "content": "metric,n,mean\nplanning_time_s,3,0.06\n"}))
                return SimpleNamespace(success=True, code="OK", message="ok", result_json=json.dumps({"success": True, "format": "json", "table": [{"metric": "planning_time_s", "n": 3, "mean": 0.06}], "rows": [{"metric": "planning_time_s", "n": 3, "mean": 0.06}]}))
            if operation == "visualize":
                return SimpleNamespace(success=True, code="OK", message="ok", result_json=json.dumps({"success": True, "run_id": payload.get("run_id"), "version": payload.get("version"), "speed_factor": payload.get("speed_factor"), "topic": "/planning/benchmark/replay", "sent": True, "confirmed": None, "no_execution": True}))
            if operation == "list_experiments":
                return SimpleNamespace(success=True, code="OK", message="ok", result_json=json.dumps({"success": True, "items": [{"experiment_id": "exp_1"}], "next_cursor": "cursor_2", "total": 1, "limit": int(payload.get("limit", 50))}))
            if operation == "runs":
                return SimpleNamespace(success=True, code="OK", message="ok", result_json=json.dumps({"success": True, "items": [{"run_id": "run_1", "series_id": "s1"}], "next_cursor": None, "total": 1}))
            if operation == "run":
                return SimpleNamespace(success=True, code="OK", message="ok", result_json=json.dumps({"success": True, "run_id": payload.get("run_id"), "experiment_id": "exp_1", "outcome": "SUCCESS"}))
            if operation == "timeseries":
                if payload.get("format") == "csv":
                    content = "index,time_s,value,position_value\n0,0.0,0.0,0.0\n1,0.5,0.25,0.25\n"
                    return SimpleNamespace(success=True, code="OK", message="ok", result_json=json.dumps({"success": True, "format": "csv", "content": content}))
                return SimpleNamespace(success=True, code="OK", message="ok", result_json=json.dumps({"success": True, "format": "json", "rows": [{"index": 0, "time_s": 0.0, "value": 0.0}, {"index": 1, "time_s": 0.5, "value": 0.25}], "version": payload.get("version")}))
        raise AssertionError(f"Неожиданный вызов: {srv_name} {request}")

    client, calls = _client_with(monkeypatch, handler)
    # Сцены и версии.
    response = client.get("/api/v1/benchmarks/scenes")
    assert response.status_code == 200
    response = client.post("/api/v1/benchmarks/scenes", json={"name": "Ячейка", "description": "Стол"})
    assert response.status_code == 200
    assert response.json()["scene"]["scene_id"] == "scene_1"
    response = client.post("/api/v1/benchmarks/scenes/scene_1/versions", json={"description": "Новое положение"})
    assert response.json()["version"] == "v2"
    response = client.get("/api/v1/benchmarks/scenes/scene_1/versions/v2")
    assert response.json()["version"] == "v2"
    # Захват и явный выбор сегментированного предпросмотра.
    response = client.post("/api/v1/benchmarks/captures")
    assert response.json()["capture_id"] == "cap_1"
    response = client.get("/api/v1/benchmarks/captures/cap_1")
    assert response.json()["items"][0]["segment_count"] == 2
    response = client.post("/api/v1/benchmarks/captures/cap_1/select", json={"item_index": 0, "publisher": "rviz"})
    assert response.status_code == 200
    assert len(response.json()["segments"]) == 2
    response = client.post("/api/v1/benchmarks/captures/cap_amb/select", json={"item_index": 0})
    assert response.status_code == 409
    assert response.json()["error"]["code"] == "CAPTURE_PUBLISHER_AMBIGUOUS"
    response = client.delete("/api/v1/benchmarks/captures/cap_1")
    assert response.json()["state"] == "closed"
    # Импорт с ошибкой: 422, русская причина, поле, без локального пути.
    response = client.post("/api/v1/benchmarks/imports", json={"content": "bad", "format": "csv"})
    assert response.status_code == 422
    error_text = json.dumps(response.json(), ensure_ascii=False)
    assert "line:3" in error_text
    assert "/home/" not in error_text
    assert any("\u0400" <= ch <= "\u04ff" for ch in error_text)
    response = client.post("/api/v1/benchmarks/imports", json={"content": "time_from_start,joint1\n0,0\n"})
    assert response.status_code == 200
    assert response.json()["source_id"] == "src_1"
    assert client.get("/api/v1/benchmarks/sources").status_code == 200
    assert client.get("/api/v1/benchmarks/sources/src_1").json()["analysis_scene"]["provided"] is True
    # Анализ и версионный пересчёт через таблицы.
    response = client.post(
        "/api/v1/benchmarks/analyses",
        json={"source_ids": ["run_1", "run_2"], "settings": {"clearance_thresholds": [0.05]}},
    )
    assert response.status_code == 200
    assert response.json()["analysis_id"] == "ana_1"
    assert response.json()["immutable"] is True
    response = client.post(
        "/api/v1/benchmarks/analyses",
        json={"source_ids": ["run_1"], "settings": {"clearance_thresholds": [0.08], "retime": {"velocity_scaling": 0.5}}},
    )
    assert response.status_code == 200
    assert client.get("/api/v1/benchmarks/analyses/ana_1").status_code == 200
    response = client.get("/api/v1/benchmarks/analyses/ana_1/tables/summary_mean")
    assert response.json()["table"][0]["n"] == 3
    response = client.get(
        "/api/v1/benchmarks/analyses/ana_1/tables/summary_mean",
        params={"format": "csv"},
    )
    assert response.status_code == 200
    assert response.headers["content-type"].startswith("text/csv")
    assert "planning_time_s,3,0.06" in response.text
    # Визуализация сохранённой траектории и отсутствие действий привода.
    response = client.post(
        "/api/v1/benchmarks/experiments/exp_1/runs/run_1/visualize",
        json={"version": "normalized", "speed_factor": 0.5, "repeat": True, "show_tcp": True},
    )
    assert response.status_code == 200
    assert response.json()["topic"] == "/planning/benchmark/replay"
    assert response.json()["confirmed"] is None
    assert response.json()["sent"] is True
    visualize_call = [req for name, req, *_ in calls if name == "/planning/experiment/command" and req.operation == "visualize"][-1]
    visualize_payload = json.loads(visualize_call.request_json)
    assert visualize_payload["speed_factor"] == 0.5 and visualize_payload["show_tcp"] is True
    # Ни одного обращения к сервисам движения/привода.
    assert all(
        name in ("/planning/experiment/command",)
        for name, *_ in calls
    )
    # Списки, курсоры и временные ряды JSON/CSV конкретного участка и оси.
    response = client.get(
        "/api/v1/benchmarks/experiments",
        params={"limit": 10, "cursor": "cursor_1", "planner": "ompl/RRTConnect", "outcome": "SUCCESS"},
    )
    assert response.status_code == 200
    assert response.json()["next_cursor"] == "cursor_2"
    list_call = [req for name, req, *_ in calls if name == "/planning/experiment/command" and req.operation == "list_experiments"][-1]
    list_payload = json.loads(list_call.request_json)
    assert list_payload["limit"] == 10 and list_payload["outcome"] == "SUCCESS"
    response = client.get(
        "/api/v1/benchmarks/experiments/exp_1/runs",
        params={"outcome": "FAILED", "variant_id": "var_1"},
    )
    assert response.status_code == 200
    assert response.json()["items"][0]["run_id"] == "run_1"
    response = client.get("/api/v1/benchmarks/experiments/exp_1/runs/run_1")
    assert response.status_code == 200
    response = client.get(
        "/api/v1/benchmarks/experiments/exp_1/runs/run_1/timeseries",
        params={"version": "normalized", "axis": "joint1", "segment": "work"},
    )
    assert response.status_code == 200
    assert response.json()["rows"][1]["value"] == 0.25
    ts_call = [req for name, req, *_ in calls if name == "/planning/experiment/command" and req.operation == "timeseries"][-1]
    assert json.loads(ts_call.request_json)["axis"] == "joint1"
    response = client.get(
        "/api/v1/benchmarks/experiments/exp_1/runs/run_1/timeseries",
        params={"version": "normalized", "axis": "joint1", "segment": "work", "format": "csv"},
    )
    assert response.status_code == 200
    assert response.headers["content-type"].startswith("text/csv")
    assert "index,time_s,value" in response.text


def test_api_archive_chunk_streaming_and_http_error_codes(monkeypatch):
    archive_payload = b"PK\x03\x04test-archive-content-for-chunking"
    digest = hashlib.sha256(archive_payload).hexdigest()
    chunk_calls = []
    error_code = {"value": "EXPERIMENT_NOT_FOUND"}

    def handler(srv_name, request, srv_type):
        if srv_name == "/planning/experiment/command":
            payload = json.loads(request.request_json or "{}")
            if request.operation == "prepare_download":
                return SimpleNamespace(
                    success=True, code="OK", message="ok",
                    result_json=json.dumps(
                        {
                            "success": True,
                            "transfer_id": "transfer_1",
                            "size": len(archive_payload),
                            "sha256": digest,
                            "filename": "experiment_exp_1.zip",
                        }
                    ),
                )
            if request.operation in ("read", "get_experiment"):
                code = error_code["value"]
                return SimpleNamespace(
                    success=False, code=code, message=f"Ошибка {code} в /home/secret/store/file",
                    result_json=json.dumps({"success": False, "code": code, "message": f"Ошибка {code} в /home/secret/store/file"}),
                )
            if request.operation == "runs":
                return SimpleNamespace(
                    success=True, code="OK", message="ok",
                    result_json=json.dumps({"success": True, "items": [{"run_id": "run_1"}], "total": 1, "next_cursor": None}),
                )
        if srv_name == "/planning/experiment/chunk":
            chunk_calls.append(request)
            offset = int(request.offset)
            chunk = archive_payload[offset: offset + 7]
            next_offset = offset + len(chunk)
            done = next_offset >= len(archive_payload)
            return SimpleNamespace(
                success=True, code="OK", message="Порция передана",
                status="completed" if done else "open",
                data=list(chunk), next_offset=next_offset, done=done,
                size=len(archive_payload), sha256=digest,
            )
        if srv_name == "/motion/submit_experiment":
            return SimpleNamespace(success=False, code="QUOTA_EXCEEDED", message="Квота очереди исчерпана; повторите позже")
        raise AssertionError(srv_name)

    client, calls = _client_with(monkeypatch, handler)
    response = client.get("/api/v1/benchmarks/experiments/exp_1/archive")
    assert response.status_code == 200
    assert response.content == archive_payload
    assert response.headers["content-type"].startswith("application/zip")
    assert response.headers["X-Archive-Sha256"] == digest
    assert "experiment_exp_1.zip" in response.headers["content-disposition"]
    assert len(chunk_calls) > 1
    assert [int(req.offset) for req in chunk_calls] == [
        index * 7 for index in range(len(chunk_calls))
    ]
    assert all(req.transfer_id == "transfer_1" for req in chunk_calls)
    # Серия использует тот же защищённый канал и не принимает путь файла.
    response = client.get("/api/v1/benchmarks/series_1/archive", params={"analysis_id": "ana_1"})
    assert response.status_code == 200
    assert response.content == archive_payload
    # Коды 404/409/413/422/429 и отсутствие путей сервера в сообщениях.
    assert client.get("/api/v1/benchmarks/experiments/exp_1").status_code == 404
    for code, expected in (
        ("GENERATION_BUSY", 409),
        ("IMPORT_TOO_LARGE", 413),
        ("FRAME_REQUIRED", 422),
        ("QUOTA_EXCEEDED", 429),
    ):
        error_code["value"] = code
        response = client.get("/api/v1/benchmarks/experiments/exp_1")
        assert response.status_code == expected, (code, response.status_code, response.text)
        assert response.json()["error"]["code"] == code
        assert "/home/" not in response.text
        assert any("\u0400" <= ch <= "\u04ff" for ch in response.text)
    # Превышение квоты при постановке задачи -> 429.
    response = client.post(
        "/api/v1/benchmarks/experiments",
        json={"tasks": [{"start": [0.0] * 7, "goal": {"type": "joints", "joints": [0.1] * 7}}], "planners": ["ompl/RRTConnect"]},
    )
    assert response.status_code == 429
    assert response.json()["error"]["code"] == "QUOTA_EXCEEDED"


def test_api_analyze_swept_volume_defaults_validation_tables_and_old_requests(monkeypatch):
    analyze_requests = []

    def handler(srv_name, request, srv_type):
        if srv_name == "/planning/experiment/command":
            payload = json.loads(request.request_json or "{}")
            if request.operation == "analyze":
                analyze_requests.append(payload)
                return SimpleNamespace(
                    success=True,
                    code="OK",
                    message="ok",
                    result_json=json.dumps(
                        {
                            "success": True,
                            "analysis_id": "ana_motion",
                            "immutable": True,
                            "tables": {
                                "motion_metrics": [{"metric": "swept_volume_m3", "value": None}],
                                "motion_samples": [{"kind": "linear_jerk", "norm": 1.0}],
                                "motion_statistics": [{"metric": "swept_volume_m3", "n": 0}],
                            },
                        },
                        ensure_ascii=False,
                    ),
                )
            if request.operation == "analysis_table":
                name = payload.get("name")
                if payload.get("format") == "csv":
                    return SimpleNamespace(
                        success=True,
                        code="OK",
                        message="ok",
                        result_json=json.dumps(
                            {
                                "success": True,
                                "format": "csv",
                                "content": f"metric,value\n{name},0.0\n",
                            }
                        ),
                    )
                return SimpleNamespace(
                    success=True,
                    code="OK",
                    message="ok",
                    result_json=json.dumps(
                        {
                            "success": True,
                            "format": "json",
                            "table": [{"metric": name, "value": 0.0}],
                            "rows": [{"metric": name, "value": 0.0}],
                        }
                    ),
                )
        raise AssertionError(f"Неожиданный сервис: {srv_name}")

    client, calls = _client_with(monkeypatch, handler)
    # Прежний запрос без блока swept_volume остаётся допустимым.
    response = client.post(
        "/api/v1/benchmarks/analyses",
        json={"source_ids": ["run_1"], "settings": {"clearance_thresholds": [0.05]}},
    )
    assert response.status_code == 200
    assert analyze_requests[-1]["settings"]["clearance_thresholds"] == [0.05]
    assert "swept_volume" not in analyze_requests[-1]["settings"]
    # Явное включение получает документированные значения по умолчанию.
    response = client.post(
        "/api/v1/benchmarks/analyses",
        json={"source_ids": ["run_1"], "settings": {"swept_volume": {"enabled": True}}},
    )
    assert response.status_code == 200
    forwarded = analyze_requests[-1]["settings"]["swept_volume"]
    assert forwarded["enabled"] is True
    assert forwarded["voxel_size_m"] == pytest.approx(0.01)
    assert forwarded["origin_m"] == [0.0, 0.0, 0.0]
    assert forwarded["max_joint_step_rad"] == pytest.approx(0.01)
    assert set(forwarded["limits"]) >= {"max_poses", "max_cells", "max_checks", "max_time_s"}
    # Недопустимые шаги и формат начала сетки отклоняются до вызова ROS.
    calls_before = len(analyze_requests)
    invalid_payloads = [
        {"swept_volume": {"enabled": True, "voxel_size_m": 0}},
        {"swept_volume": {"enabled": True, "voxel_size_m": -0.01}},
        {"swept_volume": {"enabled": True, "max_joint_step_rad": 0}},
        {"swept_volume": {"enabled": True, "max_joint_step_rad": -0.1}},
        {"swept_volume": {"enabled": True, "origin_m": [0.0, 0.0]}},
        {"swept_volume": {"enabled": True, "origin_m": [0.0, 0.0, 0.0, 0.0]}},
        {"swept_volume": {"enabled": True, "origin_m": [0.0, "abc", 0.0]}},
        {"swept_volume": {"enabled": True, "origin_m": "0,0,0"}},
        {"swept_volume": {"enabled": True, "limits": {"max_cells": -1}}},
        {"swept_volume": "on"},
    ]
    for settings in invalid_payloads:
        response = client.post(
            "/api/v1/benchmarks/analyses",
            json={"source_ids": ["run_1"], "settings": settings},
        )
        assert response.status_code == 422, (settings, response.text)
        body = response.json()
        assert body["error"]["code"] == "VALIDATION_ERROR"
        assert any("\u0400" <= ch <= "\u04ff" for ch in body["error"]["message"])
    assert len(analyze_requests) == calls_before
    # Другой допустимый шаг передаётся без подмены.
    response = client.post(
        "/api/v1/benchmarks/analyses",
        json={
            "source_ids": ["run_1"],
            "settings": {
                "swept_volume": {
                    "enabled": True,
                    "voxel_size_m": 0.02,
                    "origin_m": [-0.5, 0.0, 0.25],
                    "max_joint_step_rad": 0.005,
                }
            },
        },
    )
    assert response.status_code == 200
    assert analyze_requests[-1]["settings"]["swept_volume"]["voxel_size_m"] == pytest.approx(0.02)
    assert analyze_requests[-1]["settings"]["swept_volume"]["origin_m"] == [-0.5, 0.0, 0.25]
    # Каждая из трёх таблиц доступна в JSON и CSV UTF-8.
    for name in ("motion_metrics", "motion_samples", "motion_statistics"):
        json_response = client.get(f"/api/v1/benchmarks/analyses/ana_motion/tables/{name}")
        assert json_response.status_code == 200
        assert json_response.json()["table"][0]["metric"] == name
        csv_response = client.get(
            f"/api/v1/benchmarks/analyses/ana_motion/tables/{name}", params={"format": "csv"}
        )
        assert csv_response.status_code == 200
        assert csv_response.headers["content-type"].startswith("text/csv")
        assert f"metric,value\n{name},0.0" in csv_response.text
    old_response = client.get("/api/v1/benchmarks/analyses/ana_motion/tables/summary_mean")
    assert old_response.status_code == 200


def test_openapi_describes_swept_volume_constraints_and_repeat_example(monkeypatch):
    def handler(srv_name, request, srv_type):
        if srv_name == "/planning/experiment/command":
            return SimpleNamespace(
                success=True,
                code="OK",
                message="ok",
                result_json=json.dumps({"success": True, "analysis_id": "ana_example", "immutable": True}),
            )
        raise AssertionError(srv_name)

    client, _calls = _client_with(monkeypatch, handler)
    response = client.get("/openapi.json")
    assert response.status_code == 200
    openapi = response.json()
    schema = openapi["components"]["schemas"]["AnalyzeRequest"]
    example = schema.get("example") or schema.get("examples")
    assert "example" in schema or "examples" in schema
    if isinstance(example, list):
        example = example[0]
    assert example is not None
    swept_example = example["settings"]["swept_volume"]
    assert swept_example["enabled"] is True
    assert swept_example["voxel_size_m"] > 0
    assert len(swept_example["origin_m"]) == 3
    assert swept_example["max_joint_step_rad"] > 0
    settings_schema = schema["properties"]["settings"]
    description = json.dumps(settings_schema, ensure_ascii=False)
    for token in ("swept_volume", "voxel_size_m", "origin_m", "max_joint_step_rad", "enabled", "limits"):
        assert token in description
    swept_schema = settings_schema.get("properties", {}).get("swept_volume", {})
    assert swept_schema.get("properties", {}).get("voxel_size_m", {}).get("exclusiveMinimum") == 0
    assert swept_schema.get("properties", {}).get("origin_m", {}).get("minItems") == 3
    assert swept_schema.get("properties", {}).get("origin_m", {}).get("maxItems") == 3
    assert swept_schema.get("properties", {}).get("max_joint_step_rad", {}).get("exclusiveMinimum") == 0
    # Документированный пример повторного анализа проходит схему и маршрут.
    response = client.post("/api/v1/benchmarks/analyses", json=example)
    assert response.status_code == 200
