"""Группа trajectories: импорт, версии, проверка, сглаживание, retime, экспорт и исполнение."""

from __future__ import annotations

from typing import Literal, Optional

from fastapi import APIRouter, Query
from fastapi.responses import JSONResponse
from iiwa_msgs.srv import (
    AuthorizeTrajectory,
    DeleteTrajectory,
    ExecuteTrajectoryTask,
    ExportTrajectory,
    GetTrajectory,
    ImportTrajectory,
    ListTrajectories,
    TransformTrajectory,
)

from ..api_common import (
    call_ros,
    cyrillic_message,
    ensure_response,
    status_for_ros_code,
    trajectory_record_dict,
)
from ..errors import ApiError, ERROR_RESPONSES
from ..models import (
    OkResponse,
    TaskAccepted,
    TrajectoryExecuteRequest,
    TrajectoryImportRequest,
    TrajectoryTransformRequest,
)

router = APIRouter(
    prefix="/api/v1/trajectories",
    tags=["trajectories"],
    responses=ERROR_RESPONSES,
)


@router.get(
    "",
    response_model=OkResponse,
    summary="Список версий траекторий",
    description="Возвращает неизменяемые версии из ROS-хранилища Motion Manager.",
)
def trajectories_list(
    limit: int = Query(0, ge=0, le=200, description="Максимальное число последних версий (0 — все)"),
):
    """Список версий траекторий."""
    request = ListTrajectories.Request()
    request.limit = int(limit)
    response = call_ros(
        ListTrajectories, "/motion/trajectories/list", request, timeout=8.0
    )
    ensure_response(response, stage="списка траекторий")
    items = [
        trajectory_record_dict(record, include_waypoints=False)
        for record in response.trajectories
    ]
    return {
        "success": True,
        "message": f"Получено версий траекторий: {len(items)}",
        "count": len(items),
        "trajectories": items,
    }


@router.post(
    "/import",
    response_model=OkResponse,
    summary="Импорт траектории CSV или JSON",
    description=(
        "Импортирует и проверяет траекторию в ROS-хранилище Motion Manager без "
        "команд приводу. Создаёт неизменяемую версию с новым идентификатором."
    ),
)
def trajectories_import(model: TrajectoryImportRequest):
    """Импорт траектории CSV или JSON."""
    request = ImportTrajectory.Request()
    request.format = str(model.format)
    request.content = str(model.content)
    request.source = str(model.source)
    response = call_ros(
        ImportTrajectory, "/motion/trajectories/import", request, timeout=30.0
    )
    if response is None:
        raise ApiError(503, "ROS_UNAVAILABLE", "Motion Manager не вернул ответ на импорт")
    if not bool(response.success):
        code = str(response.code or "INVALID_TRAJECTORY")
        message = cyrillic_message(
            str(response.message or ""), "Импорт траектории отклонён"
        )
        status = 422 if status_for_ros_code(code) == 422 else status_for_ros_code(code)
        if code.startswith("INVALID") or code in ("COLLISION", "LIMIT_VIOLATION"):
            status = 422
        raise ApiError(status, code, message)
    record = trajectory_record_dict(response.trajectory)
    return {
        "success": True,
        "message": str(response.message),
        "line": int(response.line),
        "trajectory_id": str(response.trajectory.id),
        "trajectory": record,
    }


@router.get(
    "/{trajectory_id}/export",
    response_model=OkResponse,
    summary="Экспорт версии траектории",
    description="Экспортирует сохранённую версию в CSV или JSON с точным представлением времени и положений.",
)
def trajectory_export(
    trajectory_id: str,
    format: Literal["csv", "json"] = Query("json", description="Формат экспорта: csv или json"),
):
    """Экспорт версии траектории."""
    request = ExportTrajectory.Request()
    request.trajectory_id = str(trajectory_id)
    request.format = str(format)
    response = call_ros(
        ExportTrajectory, "/motion/trajectories/export", request, timeout=15.0
    )
    ensure_response(response, stage="экспорта траектории")
    return {
        "success": True,
        "message": str(response.message),
        "trajectory_id": str(trajectory_id),
        "format": str(format),
        "content": str(response.content),
    }


@router.get(
    "/{trajectory_id}",
    response_model=OkResponse,
    summary="Версия траектории по идентификатору",
    description="Возвращает метаданные, единицы SI и точки сохранённой версии траектории.",
)
def trajectory_get(trajectory_id: str):
    """Версия траектории по идентификатору."""
    request = GetTrajectory.Request()
    request.trajectory_id = str(trajectory_id)
    response = call_ros(
        GetTrajectory, "/motion/trajectories/get", request, timeout=8.0
    )
    ensure_response(response, stage="чтения траектории")
    return {
        "success": True,
        "message": str(response.message),
        "trajectory": trajectory_record_dict(response.trajectory),
    }


@router.post(
    "/{trajectory_id}/validate",
    response_model=OkResponse,
    summary="Проверка версии траектории",
    description=(
        "Повторно проверяет структуру, лимиты, коллизии, старт, сцену и инструмент "
        "и фиксирует разрешение версии на исполнение Motion Manager."
    ),
)
def trajectory_validate(trajectory_id: str):
    """Проверка версии траектории."""
    request = AuthorizeTrajectory.Request()
    request.trajectory_id = str(trajectory_id)
    request.source = "web:rest:validate"
    response = call_ros(
        AuthorizeTrajectory, "/motion/trajectories/authorize", request, timeout=30.0
    )
    ensure_response(response, stage="проверки траектории")
    return {
        "success": True,
        "valid": True,
        "authorized": bool(response.trajectory.execution_authorized),
        "message": str(response.message),
        "trajectory": trajectory_record_dict(response.trajectory, include_waypoints=False),
    }


def _transform_trajectory(
    trajectory_id: str, operation: str, model: Optional[TrajectoryTransformRequest]
) -> dict:
    """Выполняет smooth или retime через /motion/trajectories/transform."""
    model = model or TrajectoryTransformRequest()
    request = TransformTrajectory.Request()
    request.operation = str(operation)
    request.trajectory_id = str(trajectory_id)
    request.velocity_scaling_factor = float(model.velocity_scale)
    request.acceleration_scaling_factor = float(model.acceleration_scale)
    request.source = str(model.source)
    response = call_ros(
        TransformTrajectory, "/motion/trajectories/transform", request, timeout=40.0
    )
    ensure_response(response, stage=f"операции {operation}")
    return {
        "success": True,
        "message": str(response.message),
        "source_trajectory_id": str(trajectory_id),
        "trajectory_id": str(response.trajectory.id),
        "trajectory": trajectory_record_dict(response.trajectory),
    }


@router.post(
    "/{trajectory_id}/smooth",
    response_model=OkResponse,
    summary="Сглаживание траектории Ruckig",
    description="Создаёт новую версию траектории сглаживанием Ruckig и повторной проверкой лимитов и коллизий.",
)
def trajectory_smooth(trajectory_id: str, model: Optional[TrajectoryTransformRequest] = None):
    """Сглаживание траектории Ruckig."""
    return _transform_trajectory(trajectory_id, "smooth", model)


@router.post(
    "/{trajectory_id}/retime",
    response_model=OkResponse,
    summary="Перепараметризация траектории Ruckig",
    description="Создаёт новую версию траектории временной параметризацией Ruckig.",
)
def trajectory_retime(trajectory_id: str, model: Optional[TrajectoryTransformRequest] = None):
    """Перепараметризация траектории Ruckig."""
    return _transform_trajectory(trajectory_id, "retime", model)


@router.post(
    "/{trajectory_id}/execute",
    status_code=202,
    response_model=TaskAccepted,
    summary="Исполнение сохранённой версии траектории",
    description=(
        "Проверяет версию, выдаёт разрешение и ставит задачу исполнения в "
        "Motion Manager. Возвращает 202 и task_id; в LOCKED возвращает 409 MOTION_LOCKED."
    ),
)
def trajectory_execute(
    trajectory_id: str,
    model: TrajectoryExecuteRequest | None = None,
):
    """Исполнение сохранённой версии траектории."""
    body = model or TrajectoryExecuteRequest()
    request = ExecuteTrajectoryTask.Request()
    request.trajectory_id = str(trajectory_id)
    request.mode = str(body.mode)
    request.source = str(body.source)
    request.authorize = True
    response = call_ros(
        ExecuteTrajectoryTask,
        "/motion/trajectories/execute_task",
        request,
        timeout=40.0,
    )
    ensure_response(
        response,
        stage="постановки исполнения траектории",
        default_code="TRAJECTORY_EXECUTE_FAILED",
    )
    return JSONResponse(
        status_code=202,
        content={
            "task_id": str(response.task_id),
            "state": str(response.state or "queued"),
        },
    )


@router.delete(
    "/{trajectory_id}",
    response_model=OkResponse,
    summary="Удаление версии траектории",
    description="Удаляет неизменяемую версию из ROS-хранилища Motion Manager.",
)
def trajectory_delete(trajectory_id: str):
    """Удаление версии траектории."""
    request = DeleteTrajectory.Request()
    request.trajectory_id = str(trajectory_id)
    response = call_ros(
        DeleteTrajectory, "/motion/trajectories/delete", request, timeout=8.0
    )
    ensure_response(response, stage="удаления траектории")
    return {
        "success": True,
        "message": str(response.message),
        "trajectory_id": str(trajectory_id),
        "deleted": True,
    }
