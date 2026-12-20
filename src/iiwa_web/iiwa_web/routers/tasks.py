"""Группа tasks: список задач ROS-владельца, статус, результат и отмена."""

from __future__ import annotations

from typing import Optional

from fastapi import APIRouter, Query
from iiwa_msgs.srv import CancelMotionTask, GetMotionTask, ListMotionTasks

from ..api_common import (
    call_ros,
    cyrillic_message,
    ensure_response,
    motion_status,
    status_for_ros_code,
    task_dict,
    task_result_dict,
)
from ..errors import ApiError, ERROR_RESPONSES
from ..models import OkResponse, TaskCancelRequest

router = APIRouter(
    prefix="/api/v1/tasks",
    tags=["tasks"],
    responses=ERROR_RESPONSES,
)


def _get_task(task_id: str):
    """Читает задачу у ROS-владельца; отсутствие — 404 TASK_NOT_FOUND."""
    request = GetMotionTask.Request()
    request.task_id = str(task_id)
    response = call_ros(GetMotionTask, "/motion/task/get", request, timeout=8.0)
    if response is not None and not bool(response.success) and not bool(response.found):
        code = str(response.code or "TASK_NOT_FOUND")
        message = cyrillic_message(
            str(response.message or ""), f"Задача '{task_id}' не найдена"
        )
        raise ApiError(status_for_ros_code(code), code, message, task_id=task_id)
    ensure_response(response, stage="чтения задачи Motion Manager")
    return response


@router.get(
    "",
    response_model=OkResponse,
    summary="Список задач Motion Manager",
    description=(
        "Возвращает задачи ROS-владельца с публичными состояниями "
        "queued/running/succeeded/failed/canceled, признаком блокировки и причиной сбоя."
    ),
)
def tasks_list(
    limit: int = Query(0, ge=0, le=200, description="Максимальное число последних задач (0 — все)"),
):
    """Список задач Motion Manager."""
    request = ListMotionTasks.Request()
    request.limit = int(limit)
    response = call_ros(ListMotionTasks, "/motion/tasks", request, timeout=8.0)
    ensure_response(response, stage="чтения списка задач")
    status = motion_status().status
    items = [task_dict(task, status) for task in response.tasks]
    return {
        "success": True,
        "message": f"Получено задач: {len(items)}",
        "count": len(items),
        "tasks": items,
    }


@router.get(
    "/{task_id}",
    response_model=OkResponse,
    summary="Статус задачи Motion Manager",
    description=(
        "Опрашивайте этот маршрут после ответа HTTP 202 от POST /api/v1/motion/* или "
        "/api/v1/trajectories/{id}/execute. Возвращает публичное состояние "
        "queued/running/stopping/cancel_requested/succeeded/failed/canceled, "
        "raw_state, code, русскую причину message/reason, plan_id, trajectory_id, "
        "признак locked, stop_confirmed и флаг result_available. Когда состояние "
        "терминальное, читайте отдельный результат в GET /api/v1/tasks/{task_id}/result."
    ),
)
def tasks_get(task_id: str):
    """Статус задачи Motion Manager."""
    response = _get_task(task_id)
    data = task_dict(response.task, response.status)
    return {
        "success": True,
        "message": f"Задача '{task_id}' получена",
        **data,
        "task": data,
    }


@router.get(
    "/{task_id}/result",
    response_model=OkResponse,
    summary="Результат задачи Motion Manager",
    description=(
        "Возвращает отдельный результат завершённой задачи: state, code, русское "
        "message, plan_id, trajectory_id плана, mode/source, series_id серии "
        "бенчмарка, кандидатов параллельного планирования или причину сбоя. Пока "
        "задача в queued/running/cancel_requested/stopping, возвращается HTTP 409 "
        "TASK_NOT_FINISHED; после succeeded/failed/canceled — HTTP 200."
    ),
)
def tasks_result(task_id: str):
    """Результат задачи Motion Manager."""
    response = _get_task(task_id)
    data = task_dict(response.task, response.status)
    if data["state"] in ("queued", "running", "cancel_requested", "stopping"):
        raise ApiError(
            409,
            "TASK_NOT_FINISHED",
            f"Результат ещё не готов: задача '{task_id}' в состоянии {data['state']}",
            task_id=str(task_id),
        )
    result = task_result_dict(response.task, response.status)
    return {
        "success": True,
        "message": f"Результат задачи '{task_id}' получен",
        **result,
    }


@router.post(
    "/{task_id}/cancel",
    response_model=OkResponse,
    summary="Отменить задачу Motion Manager",
    description=(
        "Направляет отмену выполняющейся задачи в единый контролируемый останов "
        "Motion Manager. Состояние canceled не выдаётся до подтверждения останова "
        "обратной связью; при недоступности ROS возвращается 503."
    ),
)
def tasks_cancel(task_id: str, model: Optional[TaskCancelRequest] = None):
    """Отменить задачу Motion Manager."""
    request = CancelMotionTask.Request()
    request.task_id = str(task_id)
    request.reason = str(model.reason if model is not None else "")
    response = call_ros(
        CancelMotionTask, "/motion/task/cancel", request, timeout=8.0
    )
    if response is None:
        raise ApiError(503, "ROS_UNAVAILABLE", "Motion Manager не вернул ответ на отмену")
    if not bool(response.success):
        code = str(response.code or "TASK_CANCEL_FAILED")
        message = cyrillic_message(
            str(response.message or ""), f"Отмена задачи '{task_id}' отклонена"
        )
        raise ApiError(
            status_for_ros_code(code, default=409),
            code,
            message,
            task_id=str(task_id),
        )
    task_status = response.status
    task_data = task_dict(response.task, task_status) if response.task.task_id else {
        "task_id": str(task_id),
        "state": str(response.state or "cancel_requested"),
        "cancel_requested": bool(response.cancel_requested),
        "stop_confirmed": bool(response.stop_confirmed),
        "locked": bool(getattr(task_status, "locked", False)),
    }
    return {
        "success": True,
        "message": str(response.message),
        "code": str(response.code),
        "task_id": str(task_id),
        "state": str(response.state or task_data.get("state")),
        "cancel_requested": bool(response.cancel_requested),
        "stop_confirmed": bool(response.stop_confirmed),
        "locked": bool(getattr(task_status, "locked", False)),
        "stop_phase": str(getattr(task_status, "stop_phase", "")),
        "task": task_data,
    }
