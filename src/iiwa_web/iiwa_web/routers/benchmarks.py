"""Группа benchmarks: серии сравнения планировщиков, экспорт и запуск."""

from __future__ import annotations

import json
from typing import Literal

from fastapi import APIRouter, Query
from fastapi.responses import JSONResponse
from iiwa_msgs.srv import (
    ExportPlannerBenchmark,
    GetPlannerBenchmark,
    ListPlannerBenchmarks,
    SubmitBenchmarkTask,
)
from iiwa_msgs.msg import PlanningGoal

from ..api_common import (
    call_ros,
    ensure_response,
    pose_stamped_from_input,
    validate_planner_ids,
)
from ..errors import ERROR_RESPONSES
from ..models import BenchmarkRunRequest, OkResponse, TaskAccepted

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
def benchmarks_run(model: BenchmarkRunRequest):
    """Запустить серию сравнения планировщиков."""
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
