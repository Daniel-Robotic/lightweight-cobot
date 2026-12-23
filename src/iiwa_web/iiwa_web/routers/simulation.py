"""Группа simulation: время симуляции, скорость, сброс мира и объекты."""

from __future__ import annotations

from typing import Optional

from fastapi import APIRouter
from iiwa_msgs.srv import ControlSimulation, GetSimulationStatus

from ..api_common import (
    call_ros,
    cyrillic_message,
    ensure_response,
    simulation_status_dict,
    status_for_ros_code,
)
from ..errors import ApiError, ERROR_RESPONSES
from ..models import (
    OkResponse,
    SceneObjectRequest,
    SimulationSpeedRequest,
    SimulationStepRequest,
)
from ..scene_ops import (
    create_scene_object,
    delete_scene_object,
    list_scene_objects,
    update_scene_object,
)

router = APIRouter(
    prefix="/api/v1/simulation",
    tags=["simulation"],
    responses=ERROR_RESPONSES,
)


def _require_simulation_mode() -> None:
    """Проверяет симуляционный режим через /simulation/status для операций мира."""
    response = call_ros(
        GetSimulationStatus,
        "/simulation/status",
        GetSimulationStatus.Request(),
        timeout=8.0,
    )
    if response is None:
        raise ApiError(503, "ROS_UNAVAILABLE", "ROS-узел симуляции не вернул ответ")
    if not bool(getattr(response, "success", False)):
        ensure_response(response, stage="проверки режима симуляции")
    status = getattr(response, "status", None)
    if status is None or not bool(getattr(status, "in_simulation", False)):
        raise ApiError(
            409,
            "SIMULATION_DISABLED",
            "Управление объектами симуляции доступно только в режиме simulation.",
        )


@router.get(
    "/status",
    response_model=OkResponse,
    summary="Состояние симуляции",
    description="Возвращает режим, паузу, скорость, симуляционное время, согласованность сцены и ревизию.",
)
def simulation_status():
    """Состояние симуляции."""
    response = call_ros(
        GetSimulationStatus,
        "/simulation/status",
        GetSimulationStatus.Request(),
        timeout=8.0,
    )
    ensure_response(response, stage="чтения состояния симуляции")
    data = simulation_status_dict(response.status)
    return {
        "success": True,
        "message": str(response.message),
        **data,
        "status": data,
    }


@router.get(
    "/objects",
    response_model=OkResponse,
    summary="Объекты симуляции",
    description=(
        "Возвращает управляемые объекты Gazebo и Planning Scene с ревизией и эпохой мира. "
        "Доступно только в режиме simulation; в режиме real возвращает 409 SIMULATION_DISABLED."
    ),
)
def simulation_objects():
    """Объекты симуляции."""
    _require_simulation_mode()
    data = list_scene_objects()
    return {
        "success": True,
        "message": data["message"],
        "snapshot": data["snapshot"],
        "objects": data["objects"],
        "revision": data["revision"],
        "epoch": data["epoch"],
    }


def _simulation_control(operation: str, *, speed_factor: float = 0.0, steps: int = 0) -> dict:
    """Вызывает /simulation/control и отображает отказ в HTTP-код с русской причиной."""
    request = ControlSimulation.Request()
    request.operation = str(operation)
    request.speed_factor = float(speed_factor)
    request.steps = int(steps)
    response = call_ros(
        ControlSimulation, "/simulation/control", request, timeout=15.0
    )
    if response is None:
        raise ApiError(503, "ROS_UNAVAILABLE", "ROS-узел симуляции не вернул ответ")
    if not bool(response.success):
        code = str(response.code or "SIMULATION_ERROR")
        message = cyrillic_message(
            str(response.message or ""), "Операция симуляции отклонена"
        )
        if code == "SIMULATION_DISABLED":
            status = 409
        elif code in ("BRIDGE_LOST", "GAZEBO_UNAVAILABLE", "PLANNING_SCENE_UNAVAILABLE"):
            status = 503
        elif code.startswith("INVALID_") or code == "NOT_PAUSED":
            status = 422
        elif code.startswith("STALE_") or code in ("SCENE_INCONSISTENT", "RESET_MOTION_ACTIVE", "RESET_NOT_READY", "RESET_IN_PROGRESS"):
            status = 409
        else:
            status = status_for_ros_code(code, default=409)
        raise ApiError(status, code, message)
    status = simulation_status_dict(response.status)
    return {
        "success": True,
        "message": str(response.message),
        "code": str(response.code),
        "status": status,
        **status,
    }


@router.post(
    "/pause",
    response_model=OkResponse,
    summary="Пауза симуляции",
    description="Ставит Gazebo на паузу через ControlWorld. В режиме real возвращает 409 SIMULATION_DISABLED.",
)
def simulation_pause():
    """Пауза симуляции."""
    return _simulation_control("pause")


@router.post(
    "/resume",
    response_model=OkResponse,
    summary="Продолжение симуляции",
    description="Снимает паузу Gazebo через ControlWorld.",
)
def simulation_resume():
    """Продолжение симуляции."""
    return _simulation_control("resume")


@router.post(
    "/reset",
    response_model=OkResponse,
    summary="Сброс мира Gazebo",
    description="Сбрасывает мир Gazebo (эпоха мира увеличивается), в отличие от сброса движения /motion/reset.",
)
def simulation_reset():
    """Сброс мира Gazebo."""
    return _simulation_control("reset")


@router.post(
    "/step",
    response_model=OkResponse,
    summary="Одиночный физический такт симуляции",
    description="Выполняет ровно один такт на паузе; вне паузы возвращает 422 NOT_PAUSED.",
)
def simulation_step(model: Optional[SimulationStepRequest] = None):
    """Одиночный физический такт симуляции."""
    body = model or SimulationStepRequest()
    return _simulation_control("step", steps=int(body.steps))


@router.post(
    "/speed",
    response_model=OkResponse,
    summary="Коэффициент скорости симуляции",
    description="Устанавливает положительный real-time factor Gazebo. Ноль и отрицательные значения отклоняются 422.",
)
def simulation_speed(model: SimulationSpeedRequest):
    """Коэффициент скорости симуляции."""
    return _simulation_control("set_speed_factor", speed_factor=float(model.speed_factor))


@router.post(
    "/objects",
    response_model=OkResponse,
    summary="Создать объект симуляции",
    description=(
        "Создаёт объект в Gazebo и Planning Scene только в режиме simulation; "
        "в режиме real возвращает 409 SIMULATION_DISABLED."
    ),
)
def simulation_objects_create(model: SceneObjectRequest):
    """Создать объект симуляции."""
    _require_simulation_mode()
    return create_scene_object(model)


@router.put(
    "/objects/{object_id}",
    response_model=OkResponse,
    summary="Обновить объект симуляции",
    description=(
        "Полностью обновляет объект в Gazebo и Planning Scene только в режиме simulation; "
        "в режиме real возвращает 409 SIMULATION_DISABLED."
    ),
)
def simulation_objects_update(object_id: str, model: SceneObjectRequest):
    """Обновить объект симуляции."""
    _require_simulation_mode()
    return update_scene_object(object_id, model)


@router.delete(
    "/objects/{object_id}",
    response_model=OkResponse,
    summary="Удалить объект симуляции",
    description=(
        "Удаляет объект из Gazebo и Planning Scene только в режиме simulation; "
        "в режиме real возвращает 409 SIMULATION_DISABLED."
    ),
)
def simulation_objects_delete(object_id: str):
    """Удалить объект симуляции."""
    _require_simulation_mode()
    return delete_scene_object(object_id)
