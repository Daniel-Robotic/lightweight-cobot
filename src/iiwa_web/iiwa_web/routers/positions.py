"""Группа positions: именованные позиции SRDF и пользовательского хранилища."""

from __future__ import annotations

from fastapi import APIRouter
from iiwa_msgs.srv import ManageNamedPose

from ..api_common import call_ros, ensure_response, named_pose_dict
from ..errors import ERROR_RESPONSES
from ..models import (
    OkResponse,
    PositionCaptureRequest,
    PositionCreateRequest,
    PositionUpdateRequest,
)

router = APIRouter(
    prefix="/api/v1/positions",
    tags=["positions"],
    responses=ERROR_RESPONSES,
)


def _named_pose_call(
    operation: str,
    *,
    name: str = "",
    positions: list[float] | None = None,
    group: str = "",
    description: str = "",
):
    """Вызывает ROS-сервис /motion/named_poses Motion Manager."""
    request = ManageNamedPose.Request()
    request.operation = str(operation)
    request.name = str(name)
    if positions is not None:
        request.positions = [float(v) for v in positions]
    request.group = str(group)
    request.description = str(description)
    response = call_ros(ManageNamedPose, "/motion/named_poses", request, timeout=15.0)
    ensure_response(response, stage=f"операции с именованной позицией '{operation}'")
    return response


@router.get(
    "",
    response_model=OkResponse,
    summary="Список именованных позиций",
    description="Возвращает штатные позиции SRDF и пользовательские позиции из ROS-хранилища Motion Manager.",
)
def positions_list():
    """Список именованных позиций."""
    response = _named_pose_call("list")
    items = [named_pose_dict(pose) for pose in response.poses]
    return {
        "success": True,
        "message": str(response.message),
        "count": len(items),
        "positions": items,
    }


@router.post(
    "",
    response_model=OkResponse,
    summary="Создать именованную позицию",
    description="Создаёт пользовательскую позицию с семью положениями суставов в радианах.",
)
def positions_create(model: PositionCreateRequest):
    """Создать именованную позицию."""
    response = _named_pose_call(
        "create",
        name=model.name,
        positions=model.positions,
        group=model.group,
        description=model.description,
    )
    return {
        "success": True,
        "message": str(response.message),
        "name": str(model.name),
        "position": named_pose_dict(response.pose),
    }


@router.post(
    "/capture",
    response_model=OkResponse,
    summary="Захватить текущую позицию",
    description="Сохраняет свежие измеренные положения семи суставов как пользовательскую позицию.",
)
def positions_capture(model: PositionCaptureRequest):
    """Захватить текущую позицию."""
    response = _named_pose_call(
        "capture",
        name=model.name,
        group=model.group,
        description=model.description,
    )
    return {
        "success": True,
        "message": str(response.message),
        "name": str(model.name),
        "position": named_pose_dict(response.pose),
    }


@router.get(
    "/{name}",
    response_model=OkResponse,
    summary="Именованная позиция по имени",
    description="Возвращает штатную или пользовательскую позицию и её положения суставов.",
)
def positions_get(name: str):
    """Именованная позиция по имени."""
    response = _named_pose_call("get", name=name)
    return {
        "success": True,
        "message": str(response.message),
        "position": named_pose_dict(response.pose),
    }


@router.put(
    "/{name}",
    response_model=OkResponse,
    summary="Изменить именованную позицию",
    description="Изменяет пользовательскую позицию; штатные позиции SRDF защищены и возвращают 409.",
)
def positions_update(name: str, model: PositionUpdateRequest):
    """Изменить именованную позицию."""
    response = _named_pose_call(
        "update",
        name=name,
        positions=model.positions,
        group=model.group,
        description=model.description,
    )
    return {
        "success": True,
        "message": str(response.message),
        "name": str(name),
        "position": named_pose_dict(response.pose),
    }


@router.delete(
    "/{name}",
    response_model=OkResponse,
    summary="Удалить именованную позицию",
    description="Удаляет пользовательскую позицию; штатные позиции SRDF защищены и возвращают 409.",
)
def positions_delete(name: str):
    """Удалить именованную позицию."""
    response = _named_pose_call("delete", name=name)
    return {
        "success": True,
        "message": str(response.message),
        "name": str(name),
        "deleted": True,
        "position": named_pose_dict(response.pose),
    }
