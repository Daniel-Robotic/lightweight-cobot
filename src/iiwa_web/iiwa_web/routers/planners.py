"""Группа planners: реестр планировщиков, конвейеры, параметры и возможности."""

from __future__ import annotations

from fastapi import APIRouter
from iiwa_msgs.srv import GetPlannerRegistry

from ..api_common import call_ros, ensure_response, get_planner_registry
from ..config_loader import load_planning_profile
from ..errors import ApiError, ERROR_RESPONSES
from ..models import OkResponse

router = APIRouter(
    prefix="/api/v1/planners",
    tags=["planners"],
    responses=ERROR_RESPONSES,
)


def _planner_dict(entry) -> dict:
    """PlannerInfo → JSON-словарь."""
    return {
        "id": str(entry.id),
        "pipeline": str(entry.pipeline),
        "planner_id": str(entry.planner_id),
        "plugin": str(entry.plugin),
        "version": str(entry.version),
        "algorithm_type": str(entry.algorithm_type),
        "available": bool(entry.available),
        "reason": str(entry.reason),
        "supported_goals": [str(v) for v in entry.supported_goals],
        "supported_constraints": [str(v) for v in entry.supported_constraints],
        "supports_sequence": bool(entry.supports_sequence),
        "supports_blending": bool(entry.supports_blending),
    }


def _find_planner(planner_id: str):
    """Находит запись реестра по полному идентификатору или 404."""
    registry = get_planner_registry()
    normalized = str(planner_id or "").strip()
    if not normalized:
        raise ApiError(404, "PLANNER_NOT_FOUND", "Идентификатор планировщика не задан")
    for entry in registry.planners:
        if str(entry.id) == normalized:
            return registry, entry
    available = [str(entry.id) for entry in registry.planners if bool(entry.available)]
    raise ApiError(
        404,
        "PLANNER_NOT_FOUND",
        (
            f"Планировщик '{normalized}' не найден в реестре MoveIt. "
            "Допустимые идентификаторы: " + ", ".join(available)
        ),
    )


@router.get(
    "",
    response_model=OkResponse,
    summary="Реестр планировщиков MoveIt",
    description=(
        "Возвращает все записи реестра planning_native, включая недоступные, "
        "с явными идентификаторами pipeline/planner_id и русскими причинами."
    ),
)
def planners_list():
    """Реестр планировщиков MoveIt."""
    registry = get_planner_registry()
    items = [_planner_dict(entry) for entry in registry.planners]
    return {
        "success": True,
        "message": f"Получено записей реестра планировщиков: {len(items)}",
        "group_name": str(registry.group_name),
        "moveit_version": str(registry.moveit_version),
        "ompl_version": str(registry.ompl_version),
        "count": len(items),
        "available_count": sum(1 for item in items if item["available"]),
        "planners": items,
    }


@router.get(
    "/pipelines",
    response_model=OkResponse,
    summary="Конвейеры планирования",
    description="Возвращает список конвейеров MoveIt с числом доступных планировщиков.",
)
def planners_pipelines():
    """Конвейеры планирования."""
    registry = get_planner_registry()
    grouped: dict[str, dict] = {}
    for entry in registry.planners:
        pipeline = str(entry.pipeline)
        item = grouped.setdefault(
            pipeline,
            {
                "name": pipeline,
                "planners": [],
                "available_planners": [],
                "total": 0,
                "available": 0,
            },
        )
        item["total"] += 1
        item["planners"].append(str(entry.id))
        if bool(entry.available):
            item["available"] += 1
            item["available_planners"].append(str(entry.id))
    pipelines = sorted(grouped.values(), key=lambda item: item["name"])
    return {
        "success": True,
        "message": f"Получено конвейеров планирования: {len(pipelines)}",
        "group_name": str(registry.group_name),
        "moveit_version": str(registry.moveit_version),
        "pipelines": pipelines,
        "count": len(pipelines),
    }


@router.get(
    "/{planner_id:path}/parameters",
    response_model=OkResponse,
    summary="Параметры планировщика",
    description="Возвращает параметры профиля планирования и идентификацию выбранного планировщика.",
)
def planner_parameters(planner_id: str):
    """Параметры планировщика."""
    registry, entry = _find_planner(planner_id)
    profile = load_planning_profile()
    return {
        "success": True,
        "message": f"Параметры планировщика '{entry.id}' получены",
        "planner": _planner_dict(entry),
        "group_name": str(registry.group_name),
        "parameters": {
            "planning": profile.get("planning", {}),
            "kinematics": profile.get("kinematics", {}),
            "ruckig": profile.get("ruckig", {}),
        },
    }


@router.get(
    "/{planner_id:path}/capabilities",
    response_model=OkResponse,
    summary="Возможности планировщика",
    description="Возвращает поддерживаемые цели, ограничения, sequence и blending планировщика.",
)
def planner_capabilities(planner_id: str):
    """Возможности планировщика."""
    _registry, entry = _find_planner(planner_id)
    return {
        "success": True,
        "message": f"Возможности планировщика '{entry.id}' получены",
        "id": str(entry.id),
        "available": bool(entry.available),
        "reason": str(entry.reason),
        "supported_goals": [str(v) for v in entry.supported_goals],
        "supported_constraints": [str(v) for v in entry.supported_constraints],
        "supports_sequence": bool(entry.supports_sequence),
        "supports_blending": bool(entry.supports_blending),
        "algorithm_type": str(entry.algorithm_type),
    }


@router.get(
    "/{planner_id:path}",
    response_model=OkResponse,
    summary="Описание планировщика по идентификатору",
    description="Возвращает запись реестра MoveIt для полного идентификатора pipeline/planner_id.",
)
def planner_get(planner_id: str):
    """Описание планировщика по идентификатору."""
    _registry, entry = _find_planner(planner_id)
    return {
        "success": True,
        "message": f"Планировщик '{entry.id}' найден",
        "planner": _planner_dict(entry),
    }
