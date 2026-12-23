"""Группа benchmarks: серии сравнения планировщиков, экспорт и запуск."""

from __future__ import annotations

import base64
import json
import re
from typing import Literal, Optional, Union

from fastapi import APIRouter, Body, Query
from fastapi.responses import JSONResponse, Response
from iiwa_msgs.srv import (
    ExperimentChunk,
    ExperimentCommand,
    ExportPlannerBenchmark,
    GetPlannerBenchmark,
    ListPlannerBenchmarks,
    SubmitBenchmarkTask,
    SubmitExperimentTask,
)
from iiwa_msgs.msg import PlanningGoal

from ..api_common import (
    call_ros,
    cyrillic_message,
    ensure_response,
    pose_stamped_from_input,
    status_for_ros_code,
    validate_planner_ids,
)
from ..errors import ApiError, ERROR_RESPONSES
from ..models import (
    AnalyzeRequest,
    BenchmarkRunRequest,
    CaptureSelectRequest,
    ExperimentRequestModel,
    ExperimentValidateRequest,
    ImportSourceRequest,
    OkResponse,
    RepeatRequest,
    ResumeRequest,
    SceneSaveRequest,
    SceneVersionRequest,
    TaskAccepted,
    VisualizeRequest,
)

router = APIRouter(
    prefix="/api/v1/benchmarks",
    tags=["benchmarks"],
    responses=ERROR_RESPONSES,
)


def _metrics_dict(metrics) -> dict:
    """BenchmarkMetrics → JSON-словарь с явным признаком отсутствия значений."""
    return {
        "available": bool(metrics.available),
        "present": [bool(v) for v in metrics.present],
        "missing": [str(v) for v in metrics.missing],
        "planning_time_s": float(metrics.planning_time_s),
        "length_rad": float(metrics.length_rad),
        "duration_s": float(metrics.duration_s),
        "peak_velocity_rad_s": float(metrics.peak_velocity_rad_s),
        "peak_acceleration_rad_s2": float(metrics.peak_acceleration_rad_s2),
        "peak_jerk_rad_s3": float(metrics.peak_jerk_rad_s3),
        "min_clearance_m": float(metrics.min_clearance_m),
    }


def _series_dict(series) -> dict:
    """BenchmarkSeries → компактный JSON-словарь серии с сырыми запусками."""
    try:
        summary = json.loads(str(series.summary_json or "{}"))
    except Exception:
        summary = {}
    runs = []
    for item in series.runs:
        runs.append({
            "series_id": str(item.series_id),
            "index": int(item.index),
            "planner": str(item.planner),
            "pipeline": str(item.pipeline),
            "planner_id": str(item.planner_id),
            "repeat": int(item.repeat),
            "seed": str(item.seed),
            "outcome": str(item.outcome),
            "code": str(item.code),
            "message": str(item.message),
            "success": bool(item.success),
            "timed_out": bool(item.timed_out),
            "cancelled": bool(item.cancelled),
            "timeout_s": float(item.timeout_s),
            "has_trajectory": bool(item.has_trajectory),
            "metrics": _metrics_dict(item.metrics),
            "revision": int(item.revision),
            "epoch": int(item.epoch),
        })
    return {
        "series_id": str(series.series_id),
        "created_at": {
            "sec": int(series.created_at.sec),
            "nanosec": int(series.created_at.nanosec),
        },
        "group_name": str(series.group_name),
        "pose_link": str(series.pose_link),
        "start_joints": [float(v) for v in series.start_joints],
        "goal_type": str(series.goal.type),
        "moveit_version": str(series.moveit_version),
        "ompl_version": str(series.ompl_version),
        "selected_planners": [str(item.id) for item in series.selected_planners],
        "repeats": int(series.repeats),
        "seed_names": [str(v) for v in series.seed_names],
        "planning_time_budget_s": float(series.planning_time_budget_s),
        "timeout_s": float(series.timeout_s),
        "velocity_scaling": float(series.velocity_scaling),
        "acceleration_scaling": float(series.acceleration_scaling),
        "planning_attempts": int(series.planning_attempts),
        "discretization_step_s": float(series.discretization_step_s),
        "parametrization": str(series.parametrization),
        "jerk_method": str(series.jerk_method),
        "clearance_method": str(series.clearance_method),
        "revision": int(series.revision),
        "epoch": int(series.epoch),
        "total_runs": int(series.total_runs),
        "success_count": int(series.success_count),
        "failure_count": int(series.failure_count),
        "timeout_count": int(series.timeout_count),
        "cancelled_count": int(series.cancelled_count),
        "success_rate": float(series.success_rate),
        "summary": summary,
        "runs": runs,
    }


@router.post(
    "/run",
    status_code=202,
    response_model=TaskAccepted,
    summary="Запустить серию сравнения планировщиков",
    description=(
        "Ставит в очередь ROS-владельца серию сравнения явно выбранных "
        "планировщиков без команд приводу. Возвращает 202 и task_id; "
        "result задачи содержит series_id."
    ),
)
def benchmarks_run(model: Union[BenchmarkRunRequest, ExperimentRequestModel]):
    """Запустить серию сравнения планировщиков.

    Старый запрос без расширений сохраняет прежние значения по умолчанию,
    ограничения профиля ROS и форму ответа. Расширенный запрос с tasks,
    parameters, variants или grid проходит новую проверку и ставится как
    эксперимент через SubmitExperimentTask.
    """
    if isinstance(model, BenchmarkRunRequest):
        planners = validate_planner_ids(model.planners)
        goal = PlanningGoal()
        goal.type = str(model.goal_type)
        if model.goal_type == "joints":
            goal.joints = [float(v) for v in (model.joints or [])]
        elif model.goal_type == "pose":
            goal.pose = pose_stamped_from_input(model.target, str(model.frame_id or ""))
        else:
            goal.named_target = str(model.name or "")
        goal.velocity_scaling = 0.0
        goal.acceleration_scaling = 0.0
        goal.planning_attempts = 0
        goal.planning_time = 0.0
        goal.avoid_collisions = True
        request = SubmitBenchmarkTask.Request()
        request.planners = planners
        request.series_id = ""
        request.goal = goal
        request.repeats = int(model.repeats)
        request.timeout = float(model.timeout)
        response = call_ros(
            SubmitBenchmarkTask,
            "/motion/submit_benchmark",
            request,
            timeout=8.0,
        )
        ensure_response(
            response,
            stage="постановки серии сравнения планировщиков",
            default_code="BENCHMARK_START_FAILED",
        )
        return JSONResponse(
            status_code=202,
            content={
                "task_id": str(response.task_id),
                "state": str(response.state or "queued"),
            },
        )
    payload = _model_dump(model)
    accepted = _submit_experiment_task("start", payload, timeout=12.0)
    accepted["mode"] = "extended"
    return JSONResponse(status_code=202, content=accepted)


@router.get(
    "",
    response_model=OkResponse,
    summary="Список серий сравнения планировщиков",
    description="Возвращает сохранённые серии и их сводки из ROS-узла планирования.",
)
def benchmarks_list(
    limit: int = Query(0, ge=0, le=200, description="Максимальное число последних серий (0 — все)"),
):
    """Список серий сравнения планировщиков."""
    request = ListPlannerBenchmarks.Request()
    request.limit = int(limit)
    response = call_ros(
        ListPlannerBenchmarks,
        "/planning/benchmark/list",
        request,
        timeout=10.0,
    )
    ensure_response(response, stage="списка серий сравнения планировщиков")
    items = []
    for series_id, summary_text in zip(response.series_ids, response.summaries_json):
        try:
            summary = json.loads(str(summary_text))
        except Exception:
            summary = {}
        items.append({"series_id": str(series_id), "summary": summary})
    return {
        "success": True,
        "message": str(response.message),
        "count": len(items),
        "series_ids": [str(item) for item in response.series_ids],
        "benchmarks": items,
    }


@router.get(
    "/{series_id}/export",
    response_model=OkResponse,
    summary="Экспорт серии сравнения планировщиков",
    description="Возвращает JSON или CSV одной серии с единицами измерения и метриками.",
)
def benchmarks_export(
    series_id: str,
    format: Literal["json", "csv"] = Query("json", description="Формат экспорта: json или csv"),
):
    """Экспорт серии сравнения планировщиков."""
    request = ExportPlannerBenchmark.Request()
    request.series_id = str(series_id)
    request.format = str(format)
    request.path = ""
    response = call_ros(
        ExportPlannerBenchmark,
        "/planning/benchmark/export",
        request,
        timeout=15.0,
    )
    ensure_response(response, stage="экспорта серии сравнения планировщиков")
    return {
        "success": True,
        "message": str(response.message),
        "series_id": str(series_id),
        "format": str(response.format),
        "content": str(response.content),
        "path": str(response.path),
    }


# ---------------------------------------------------------------------------
# Расширенные операции /api/v1/benchmarks: каталог, сцены, эксперименты,
# источники, анализ, захват, показ и проверенный архив.
# ---------------------------------------------------------------------------

_SERVER_PATH_PATTERN = re.compile(r"/(?:home|root|tmp)/[A-Za-z0-9_./-]+")


def _client_message(message, default: str = "Операция эксперимента отклонена") -> str:
    text = cyrillic_message(str(message or ""), default)
    return _SERVER_PATH_PATTERN.sub("<локальный путь>", text)


def _experiment_status_code(code: str) -> int:
    text = str(code or "").upper()
    if text in ("QUOTA_EXCEEDED", "DISK_QUOTA_EXCEEDED", "STORAGE_QUOTA_EXCEEDED", "QUEUE_QUOTA_EXCEEDED"):
        return 429
    if text in ("IMPORT_TOO_LARGE", "CHUNK_TOO_LARGE", "ARCHIVE_TOO_LARGE", "TRANSFER_SIZE_EXCEEDED"):
        return 413
    return status_for_ros_code(text, default=422)


def _model_dump(model) -> dict:
    if hasattr(model, "model_dump"):
        return model.model_dump(exclude_none=True)
    return dict(model or {})


def _ok(result: dict, default_message: str = "Операция выполнена") -> dict:
    payload = dict(result or {})
    payload["success"] = bool(payload.get("success", True))
    payload["message"] = _client_message(payload.get("message") or default_message, default_message)
    return payload


def _experiment_command(
    operation: str,
    payload: Optional[dict] = None,
    *,
    task_id: str = "",
    version: str = "1",
    timeout: float = 15.0,
) -> dict:
    request = ExperimentCommand.Request()
    request.operation = str(operation)
    request.task_id = str(task_id or "")
    request.version = str(version or "1")
    request.request_json = json.dumps(
        payload or {}, ensure_ascii=False, sort_keys=True, allow_nan=False
    )
    response = call_ros(
        ExperimentCommand,
        "/planning/experiment/command",
        request,
        timeout=float(timeout),
    )
    if response is None:
        raise ApiError(
            503,
            "ROS_UNAVAILABLE",
            "Владелец экспериментов не вернул ответ на команду",
        )
    parsed: dict = {}
    try:
        loaded = json.loads(str(getattr(response, "result_json", "") or "{}"))
        if isinstance(loaded, dict):
            parsed = loaded
    except Exception:
        parsed = {}
    if not bool(getattr(response, "success", False)):
        code = str(getattr(response, "code", "") or parsed.get("code") or "EXPERIMENT_ERROR")
        message = (
            str(getattr(response, "message", "") or parsed.get("message") or "Команда эксперимента отклонена")
        )
        field_name = str(parsed.get("field") or "")
        if field_name and field_name not in message:
            message = f"{message} (поле: {field_name})"
        raise ApiError(
            _experiment_status_code(code),
            code,
            _client_message(message, "Команда эксперимента отклонена"),
        )
    if parsed.get("success") is False:
        code = str(parsed.get("code") or getattr(response, "code", "") or "EXPERIMENT_ERROR")
        message = str(parsed.get("message") or "Команда эксперимента отклонена")
        field_name = str(parsed.get("field") or "")
        if field_name and field_name not in message:
            message = f"{message} (поле: {field_name})"
        raise ApiError(
            _experiment_status_code(code),
            code,
            _client_message(message, "Команда эксперимента отклонена"),
        )
    return parsed


def _submit_experiment_task(operation: str, payload: dict, *, timeout: float = 12.0) -> dict:
    request = SubmitExperimentTask.Request()
    request.operation = str(operation)
    request.version = "1"
    request.request_json = json.dumps(
        payload or {}, ensure_ascii=False, sort_keys=True, allow_nan=False
    )
    response = call_ros(
        SubmitExperimentTask,
        "/motion/submit_experiment",
        request,
        timeout=float(timeout),
    )
    if response is None:
        raise ApiError(503, "ROS_UNAVAILABLE", "Motion Manager не вернул ответ на постановку эксперимента")
    if not bool(getattr(response, "success", False)):
        code = str(getattr(response, "code", "") or "EXPERIMENT_START_FAILED")
        message = _client_message(
            str(getattr(response, "message", "") or "Задача эксперимента отклонена"),
            "Задача эксперимента отклонена",
        )
        raise ApiError(_experiment_status_code(code), code, message)
    return {
        "success": True,
        "task_id": str(getattr(response, "task_id", "") or ""),
        "state": str(getattr(response, "state", "") or "queued"),
        "code": str(getattr(response, "code", "") or "OK"),
        "message": _client_message(str(getattr(response, "message", "") or "Задача поставлена"), "Задача поставлена"),
    }


def _download_transfer(transfer_id: str, size: Optional[int] = None) -> bytes:
    """Скачивает файл порциями ExperimentChunk и проверяет итоговую длину."""
    buffer = bytearray()
    offset = 0
    chunks = 0
    while True:
        request = ExperimentChunk.Request()
        request.direction = "download"
        request.transfer_id = str(transfer_id)
        request.offset = int(offset)
        request.length = 256 * 1024
        request.data = []
        request.expected_size = int(size or 0)
        request.sha256 = ""
        request.final = False
        response = call_ros(
            ExperimentChunk,
            "/planning/experiment/chunk",
            request,
            timeout=30.0,
        )
        if response is None or not bool(getattr(response, "success", False)):
            code = str(getattr(response, "code", "") or "TRANSFER_FAILED")
            message = _client_message(
                str(getattr(response, "message", "") or "Не удалось получить порцию архива"),
                "Не удалось получить порцию архива",
            )
            raise ApiError(_experiment_status_code(code), code, message)
        chunk = bytes(response.data or [])
        buffer.extend(chunk)
        offset = int(response.next_offset)
        chunks += 1
        if chunks > 200000:
            raise ApiError(500, "ARCHIVE_TRANSFER_LOOP", "Передача архива превысила допустимое число порций")
        if bool(response.done):
            break
        if not chunk:
            raise ApiError(502, "ARCHIVE_TRANSFER_EMPTY", "Порция архива пуста до завершения передачи")
    if size is not None and int(size) > 0 and len(buffer) != int(size):
        raise ApiError(
            500,
            "ARCHIVE_SIZE_MISMATCH",
            f"Размер полученного архива {len(buffer)} не совпадает с заявленным {size}",
        )
    return bytes(buffer)


def _archive_response(kind: str, target_id: str, analysis_id: Optional[str] = None) -> Response:
    payload = {"kind": kind, f"{kind}_id": str(target_id)}
    if analysis_id:
        payload["analysis_id"] = str(analysis_id)
    prepared = _experiment_command("prepare_download", payload, timeout=60.0)
    content = _download_transfer(
        str(prepared.get("transfer_id") or ""),
        size=int(prepared.get("size") or 0) or None,
    )
    expected_sha = str(prepared.get("sha256") or "")
    if expected_sha:
        import hashlib

        actual = hashlib.sha256(content).hexdigest()
        if actual != expected_sha:
            raise ApiError(500, "ARCHIVE_CORRUPTED", "Контрольная сумма подготовленного архива не совпадает")
    filename = str(prepared.get("filename") or f"{kind}_{target_id}.zip")
    filename = re.sub(r"[^A-Za-z0-9_.-]", "_", filename) or "archive.zip"
    headers = {
        "Content-Disposition": f'attachment; filename="{filename}"',
        "X-Transfer-Id": str(prepared.get("transfer_id") or ""),
        "X-Archive-Sha256": expected_sha,
    }
    return Response(content=content, media_type="application/zip", headers=headers)


@router.get(
    "/parameters",
    response_model=OkResponse,
    summary="Каталог параметров пары pipeline/planner_id",
    description=(
        "Возвращает поддерживаемые и неподтверждённые параметры с типом, единицами, "
        "границами, зависимостями, значением профиля и способом проверки."
    ),
)
def benchmarks_parameters(
    pipeline: str = Query(..., description="Конвейер MoveIt, например ompl или chomp"),
    planner_id: str = Query(..., description="Идентификатор планировщика, например RRTConnect"),
    version: Optional[str] = Query(None, description="Версия установленного плагина"),
):
    result = _experiment_command(
        "parameters",
        {"pipeline": pipeline, "planner_id": planner_id, "version": version},
        timeout=15.0,
    )
    return _ok(result, "Каталог параметров получен")


@router.post(
    "/validate",
    response_model=OkResponse,
    summary="Проверка и подготовка плана эксперимента",
    description=(
        "Проверяет явные пары алгоритмов, цели, frame_id, параметры, варианты/сетку, "
        "квоты и отпечаток до планирования; возвращает PreparedPlan без запуска."
    ),
)
def benchmarks_validate(
    model: Union[ExperimentRequestModel, ExperimentValidateRequest] = Body(...),
):
    if isinstance(model, ExperimentValidateRequest):
        payload = {}
        if model.request is not None:
            payload["request"] = _model_dump(model.request)
        if model.preparation_id:
            payload["preparation_id"] = model.preparation_id
    else:
        payload = _model_dump(model)
    result = _experiment_command("validate", payload, timeout=30.0)
    return _ok(result, "План эксперимента подготовлен")


@router.get(
    "/scenes",
    response_model=OkResponse,
    summary="Список подтверждённых сцен",
    description="Начальная библиотека пуста; версии сцен неизменяемы.",
)
def scenes_list():
    return _ok(_experiment_command("scenes", timeout=10.0), "Библиотека сцен получена")


@router.post(
    "/scenes",
    response_model=OkResponse,
    summary="Сохранить подтверждённый снимок сцены",
    description="Фиксирует текущую согласованную сцену либо переданный подтверждённый снимок.",
)
def scenes_save(model: SceneSaveRequest):
    result = _experiment_command("save_scene", _model_dump(model), timeout=30.0)
    return _ok(result, "Сцена сохранена")


@router.get(
    "/scenes/{scene_id}/versions/{version}",
    response_model=OkResponse,
    summary="Неизменяемая версия сцены",
    description="Возвращает паспорт и снимок указанной версии сцены.",
)
def scenes_version_get(scene_id: str, version: str):
    result = _experiment_command(
        "get_scene", {"scene_id": scene_id, "version": version}, timeout=15.0
    )
    return _ok(result, "Версия сцены получена")


@router.post(
    "/scenes/{scene_id}/versions",
    response_model=OkResponse,
    summary="Создать новую версию сцены",
    description="Создаёт неизменяемую версию, не изменяя предыдущие снимки.",
)
def scenes_version_create(
    scene_id: str, model: Optional[SceneVersionRequest] = Body(None)
):
    payload = {"scene_id": scene_id}
    if model is not None:
        payload.update(_model_dump(model))
    result = _experiment_command("scene_version", payload, timeout=30.0)
    return _ok(result, "Версия сцены создана")


@router.get(
    "/scenes/{scene_id}",
    response_model=OkResponse,
    summary="Описание сцены и её версий",
    description="Возвращает метаданные сцены и перечень неизменяемых версий.",
)
def scenes_get(scene_id: str):
    result = _experiment_command("get_scene", {"scene_id": scene_id}, timeout=15.0)
    return _ok(result, "Сцена получена")


@router.get(
    "/experiments",
    response_model=OkResponse,
    summary="Список экспериментов с фильтрами и курсором",
    description="Постраничный список с устойчивым курсором и фильтрами по операции, сцене, алгоритму, варианту, источнику, исходу и участку.",
)
def experiments_list(
    limit: int = Query(50, ge=1, le=200, description="Размер страницы"),
    cursor: Optional[str] = Query(None, description="Непрозрачный курсор устойчивой пагинации"),
    operation_id: Optional[str] = Query(None, description="Фильтр по operation_id"),
    scene_version: Optional[str] = Query(None, description="Фильтр по версии сцены"),
    planner: Optional[str] = Query(None, description="Фильтр по pipeline/planner_id"),
    variant_id: Optional[str] = Query(None, description="Фильтр по variant_id"),
    outcome: Optional[str] = Query(None, description="Фильтр по исходу попытки"),
    source: Optional[str] = Query(None, description="Фильтр по источнику"),
    segment: Optional[str] = Query(None, description="Фильтр по участку"),
):
    payload = {
        key: value
        for key, value in (
            ("limit", limit), ("cursor", cursor), ("operation_id", operation_id),
            ("scene_version", scene_version), ("planner", planner),
            ("variant_id", variant_id), ("outcome", outcome), ("source", source),
            ("segment", segment),
        )
        if value is not None
    }
    result = _experiment_command("list_experiments", payload, timeout=15.0)
    return _ok(result, "Список экспериментов получен")


@router.post(
    "/experiments",
    status_code=202,
    response_model=TaskAccepted,
    summary="Поставить подготовленный эксперимент",
    description=(
        "Принимает запрос эксперимента или preparation_id/plan; возвращает 202 и task_id. "
        "Прогресс, исходы и отмена доступны через /api/v1/tasks и /experiments."
    ),
)
def experiments_create(model: ExperimentRequestModel):
    payload = _model_dump(model)
    accepted = _submit_experiment_task("start", payload)
    return JSONResponse(status_code=202, content=accepted)


@router.get(
    "/experiments/{experiment_id}",
    response_model=OkResponse,
    summary="Паспорт и прогресс эксперимента",
    description="Возвращает конфигурацию, серии, счётчики слотов, исходы и ссылки на попытки.",
)
def experiments_get(experiment_id: str):
    return _ok(
        _experiment_command("read", {"experiment_id": experiment_id}, timeout=15.0),
        "Эксперимент получен",
    )


@router.post(
    "/experiments/{experiment_id}/repeat",
    status_code=202,
    response_model=TaskAccepted,
    summary="Повторить эксперимент с заменами",
    description=(
        "Создаёт новый experiment_id со ссылкой на родителя, сохраняя раскрытые старт, "
        "цель и версию сцены; замены передаются явно и проверяются до запуска."
    ),
)
def experiments_repeat(
    experiment_id: str, model: Optional[RepeatRequest] = Body(None)
):
    payload = {"experiment_id": experiment_id}
    if model is not None:
        payload.update(_model_dump(model))
    accepted = _submit_experiment_task("repeat", payload)
    return JSONResponse(status_code=202, content=accepted)


@router.post(
    "/experiments/{experiment_id}/resume",
    status_code=202,
    response_model=TaskAccepted,
    summary="Явно продолжить эксперимент после сбоя",
    description=(
        "Пропускает все терминальные результаты, включая таймауты, и выдаёт "
        "исключительное право нового поколения; смена условий запрещена."
    ),
)
def experiments_resume(
    experiment_id: str, model: Optional[ResumeRequest] = Body(None)
):
    payload = {"experiment_id": experiment_id}
    if model is not None:
        dumped = _model_dump(model)
        if dumped.get("overrides"):
            raise ApiError(
                409,
                "CONDITIONS_CHANGE_FORBIDDEN",
                "Продолжение не принимает замены условий; для нового опыта используйте repeat",
            )
        if dumped.get("expected_fingerprint"):
            payload["expected_fingerprint"] = dumped["expected_fingerprint"]
    accepted = _submit_experiment_task("resume", payload)
    return JSONResponse(status_code=202, content=accepted)


@router.get(
    "/experiments/{experiment_id}/runs",
    response_model=OkResponse,
    summary="Попытки эксперимента с фильтрами и курсором",
    description="Возвращает постраничный список попыток с устойчивым курсором и фильтрами.",
)
def experiments_runs(
    experiment_id: str,
    limit: int = Query(100, ge=1, le=500, description="Размер страницы"),
    cursor: Optional[str] = Query(None, description="Непрозрачный курсор"),
    series_id: Optional[str] = Query(None, description="Фильтр по series_id"),
    operation_id: Optional[str] = Query(None, description="Фильтр по operation_id"),
    scene_version: Optional[str] = Query(None, description="Фильтр по версии сцены"),
    planner: Optional[str] = Query(None, description="Фильтр по pipeline/planner_id"),
    variant_id: Optional[str] = Query(None, description="Фильтр по variant_id"),
    source: Optional[str] = Query(None, description="Фильтр по источнику"),
    outcome: Optional[str] = Query(None, description="Фильтр по исходу"),
    segment: Optional[str] = Query(None, description="Фильтр по участку"),
):
    payload = {
        "experiment_id": experiment_id,
        **{
            key: value
            for key, value in (
                ("limit", limit), ("cursor", cursor), ("series_id", series_id),
                ("operation_id", operation_id), ("scene_version", scene_version),
                ("planner", planner), ("variant_id", variant_id),
                ("source", source), ("outcome", outcome), ("segment", segment),
            )
            if value is not None
        },
    }
    result = _experiment_command("runs", payload, timeout=20.0)
    return _ok(result, "Попытки эксперимента получены")


@router.get(
    "/experiments/{experiment_id}/runs/{run_id}",
    response_model=OkResponse,
    summary="Отдельная попытка эксперимента",
    description="Возвращает этапы, настройки, исходы, диагностику, метрики и доступные версии траектории.",
)
def experiments_run_get(experiment_id: str, run_id: str):
    result = _experiment_command("run", {"run_id": run_id, "experiment_id": experiment_id}, timeout=15.0)
    if result.get("experiment_id") and str(result.get("experiment_id")) != str(experiment_id):
        raise ApiError(404, "RUN_NOT_FOUND", f"Попытка '{run_id}' не принадлежит эксперименту '{experiment_id}'")
    return _ok(result, "Попытка получена")


@router.get(
    "/experiments/{experiment_id}/runs/{run_id}/timeseries",
    response_model=OkResponse,
    summary="Временной ряд попытки JSON/CSV",
    description="Возвращает версию raw или normalized, участок и ось; формат JSON или CSV.",
    responses=ERROR_RESPONSES,
)
def experiments_run_timeseries(
    experiment_id: str,
    run_id: str,
    version: Literal["raw", "normalized"] = Query("normalized", description="Версия траектории"),
    axis: Optional[str] = Query(None, description="Ось или сустав, например joint1 или velocity"),
    segment: Optional[str] = Query(None, description="Имя участка или JSON границ {start_index,end_index}"),
    format: Literal["json", "csv"] = Query("json", description="Формат ответа"),
):
    payload = {"run_id": run_id, "version": version, "axis": axis, "format": format}
    if segment:
        try:
            parsed_segment = json.loads(segment)
            payload["segment"] = parsed_segment if isinstance(parsed_segment, dict) else segment
        except Exception:
            payload["segment"] = segment
    if axis is not None:
        payload["axis"] = axis
    result = _experiment_command("timeseries", payload, timeout=30.0)
    if format == "csv":
        return Response(
            content=str(result.get("content") or result.get("csv") or ""),
            media_type="text/csv; charset=utf-8",
            headers={"Content-Disposition": f'attachment; filename="{run_id}_{version}.csv"'},
        )
    return JSONResponse(content=_ok(result, "Временной ряд получен"))


@router.post(
    "/experiments/{experiment_id}/runs/{run_id}/visualize",
    response_model=OkResponse,
    summary="Повторно показать сохранённую траекторию в RViz",
    description=(
        "Публикует отдельную тему /planning/benchmark/replay и маркеры TCP; "
        "не перепланирует, не исполняет и не изменяет архив."
    ),
)
def experiments_run_visualize(
    experiment_id: str,
    run_id: str,
    model: Optional[VisualizeRequest] = Body(None),
):
    payload = {"run_id": run_id, "experiment_id": experiment_id}
    if model is not None:
        payload.update(_model_dump(model))
    result = _experiment_command("visualize", payload, timeout=30.0)
    return _ok(result, "Запрос показа обработан")


@router.post(
    "/captures",
    response_model=OkResponse,
    summary="Открыть сеанс захвата DisplayTrajectory",
    description="Создаёт сеанс пассивного захвата без ретроспективной доставки старых сообщений.",
)
def captures_open():
    return _ok(_experiment_command("captures_open", timeout=10.0), "Сеанс захвата открыт")


@router.get(
    "/captures",
    response_model=OkResponse,
    summary="Список сеансов захвата",
    description="Возвращает открытые и закрытые сеансы захвата DisplayTrajectory.",
)
def captures_sessions():
    return _ok(_experiment_command("captures_list", timeout=10.0), "Сеансы захвата получены")


@router.get(
    "/captures/{capture_id}",
    response_model=OkResponse,
    summary="Новые предпросмотры сеанса захвата",
    description="Возвращает сообщения, полученные после открытия сеанса; выбор Publisher обязателен при нескольких издателях.",
)
def captures_get(
    capture_id: str,
    item_index: Optional[int] = Query(None, ge=0, description="Выбрать предпросмотр по индексу"),
    publisher: Optional[str] = Query(None, description="Явный издатель при выборе"),
):
    if item_index is not None or publisher is not None:
        payload = {"capture_id": capture_id}
        if item_index is not None:
            payload["item_index"] = item_index
        if publisher is not None:
            payload["publisher"] = publisher
        result = _experiment_command("capture_select", payload, timeout=20.0)
        return _ok(result, "Предпросмотр выбран")
    result = _experiment_command("captures_list", {"capture_id": capture_id}, timeout=10.0)
    return _ok(result, "Предпросмотры захвата получены")


@router.post(
    "/captures/{capture_id}/select",
    response_model=OkResponse,
    summary="Выбрать конкретный предпросмотр",
    description="Сохраняет выбранный предпросмотр как независимый источник без исполнения.",
)
def captures_select(capture_id: str, model: CaptureSelectRequest = Body(...)):
    payload = {"capture_id": capture_id, **_model_dump(model)}
    result = _experiment_command("capture_select", payload, timeout=20.0)
    return _ok(result, "Предпросмотр выбран")


@router.delete(
    "/captures/{capture_id}",
    response_model=OkResponse,
    summary="Закрыть сеанс захвата",
    description="Останавливает приём новых предпросмотров; уже сохранённые остаются доступны.",
)
def captures_close(capture_id: str):
    result = _experiment_command("captures_close", {"capture_id": capture_id}, timeout=10.0)
    return _ok(result, "Сеанс захвата закрыт")


@router.post(
    "/imports",
    response_model=OkResponse,
    summary="Импортировать внешний JSON/CSV источник",
    description="Сохраняет оригинал, проверяет оси/время/единицы с номером строки и не подставляет нули вместо производных.",
)
def imports_create(model: ImportSourceRequest):
    payload = _model_dump(model)
    result = _experiment_command("import_source", payload, timeout=30.0)
    return _ok(result, "Источник импортирован")


@router.get(
    "/sources",
    response_model=OkResponse,
    summary="Список источников",
    description="Возвращает сохранённые бенчмарки, захваты и импорты с курсором.",
)
def sources_list(
    limit: int = Query(100, ge=1, le=500, description="Размер страницы"),
    cursor: Optional[str] = Query(None, description="Непрозрачный курсор"),
    kind: Optional[str] = Query(None, description="Тип источника: import, capture, benchmark"),
):
    payload = {"limit": limit}
    if cursor:
        payload["cursor"] = cursor
    if kind:
        payload["kind"] = kind
    return _ok(_experiment_command("sources_list", payload, timeout=15.0), "Источники получены")


@router.get(
    "/sources/{source_id}",
    response_model=OkResponse,
    summary="Источник по идентификатору",
    description="Возвращает ряды, происхождение, доступность производных и отдельные сцены анализа/происхождения.",
)
def sources_get(source_id: str):
    return _ok(
        _experiment_command("get_source", {"source_id": source_id}, timeout=15.0),
        "Источник получен",
    )


@router.post(
    "/analyses",
    response_model=OkResponse,
    summary="Анализ попыток или источников",
    description="Создаёт неизменяемый анализ с таблицами, версией, настройками и зерном без повторного планирования.",
)
def analyses_create(model: AnalyzeRequest):
    payload = _model_dump(model)
    if not payload.get("source_ids") and payload.get("run_ids"):
        payload["source_ids"] = payload["run_ids"]
    result = _experiment_command("analyze", payload, timeout=120.0)
    return _ok(result, "Анализ сформирован")


@router.get(
    "/analyses/{analysis_id}",
    response_model=OkResponse,
    summary="Результат анализа",
    description="Возвращает неизменяемый анализ, входные идентификаторы, параметры и таблицы.",
)
def analyses_get(analysis_id: str):
    return _ok(
        _experiment_command("get_analysis", {"analysis_id": analysis_id}, timeout=30.0),
        "Анализ получен",
    )


@router.get(
    "/analyses/{analysis_id}/tables/{name}",
    response_model=OkResponse,
    summary="Таблица анализа JSON/CSV",
    description="Возвращает таблицу анализа в JSON или CSV UTF-8.",
    responses=ERROR_RESPONSES,
)
def analyses_table(
    analysis_id: str,
    name: str,
    format: Literal["json", "csv"] = Query("json", description="Формат таблицы"),
):
    result = _experiment_command(
        "analysis_table",
        {"analysis_id": analysis_id, "name": name, "format": format},
        timeout=60.0,
    )
    if format == "csv":
        return Response(
            content=str(result.get("content") or result.get("csv") or ""),
            media_type="text/csv; charset=utf-8",
            headers={"Content-Disposition": f'attachment; filename="{analysis_id}_{name}.csv"'},
        )
    return JSONResponse(content=_ok(result, "Таблица анализа получена"))


@router.get(
    "/experiments/{experiment_id}/archive",
    response_model=OkResponse,
    summary="Проверенный ZIP эксперимента",
    description="Готовит архив из фиксированной ревизии и отдаёт его потоково порциями ExperimentChunk.",
    responses=ERROR_RESPONSES,
)
def experiments_archive(
    experiment_id: str,
    analysis_id: Optional[str] = Query(None, description="Идентификатор анализа для таблиц summary"),
):
    return _archive_response("experiment", experiment_id, analysis_id)


@router.get(
    "/{series_id}/archive",
    response_model=OkResponse,
    summary="Проверенный ZIP серии",
    description="Отдаёт версионированный архив серии с первичными данными и таблицами.",
    responses=ERROR_RESPONSES,
)
def series_archive(
    series_id: str,
    analysis_id: Optional[str] = Query(None, description="Идентификатор анализа для таблиц summary"),
):
    return _archive_response("series", series_id, analysis_id)


@router.get(
    "/{series_id}",
    response_model=OkResponse,
    summary="Серия сравнения планировщиков по идентификатору",
    description="Возвращает снимок задачи, сырые запуски и сводку серии.",
)
def benchmarks_get(series_id: str):
    """Серия сравнения планировщиков по идентификатору."""
    request = GetPlannerBenchmark.Request()
    request.series_id = str(series_id)
    response = call_ros(
        GetPlannerBenchmark,
        "/planning/benchmark/get",
        request,
        timeout=10.0,
    )
    ensure_response(response, stage="чтения серии сравнения планировщиков")
    return {
        "success": True,
        "message": str(response.message),
        "series": _series_dict(response.series),
    }
