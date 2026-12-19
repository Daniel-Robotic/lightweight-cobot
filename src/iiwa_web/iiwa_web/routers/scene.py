"""Группа scene: объекты сцены, захват/освобождение и проверка коллизий."""

from __future__ import annotations

from fastapi import APIRouter
from iiwa_msgs.srv import GetScene

from ..api_common import call_ros, ensure_response, scene_snapshot_dict
from ..errors import ERROR_RESPONSES
from ..models import (
    AttachRequest,
    CollisionRequest,
    DetachRequest,
    OkResponse,
    SceneObjectRequest,
)
from ..scene_ops import (
    attach_scene_object,
    check_scene_collision,
    create_scene_object,
    delete_scene_object,
    detach_scene_object,
    update_scene_object,
)

router = APIRouter(
    prefix="/api/v1/scene",
    tags=["scene"],
    responses=ERROR_RESPONSES,
)


@router.get(
    "/objects",
    response_model=OkResponse,
    summary="Объекты сцены",
    description="Возвращает полный снимок управляемых объектов сцены с ревизией и эпохой мира.",
)
def scene_objects():
    """Объекты сцены."""
    response = call_ros(GetScene, "/scene/get_scene", GetScene.Request(), timeout=10.0)
    ensure_response(response, stage="чтения сцены")
    return {
        "success": True,
        "message": str(response.message),
        "snapshot": scene_snapshot_dict(response.snapshot),
        "objects": scene_snapshot_dict(response.snapshot)["objects"],
        "revision": int(response.snapshot.revision),
        "epoch": int(response.snapshot.epoch),
        "consistent": bool(response.snapshot.consistent),
        "stale": bool(response.snapshot.stale),
    }


@router.post(
    "/objects",
    response_model=OkResponse,
    summary="Создать объект сцены",
    description=(
        "Создаёт объект box/cylinder/sphere в Gazebo и Planning Scene. "
        "Поза задаётся в метрах и углах ABC (ZYX) в радианах. В режиме real отклоняется с 409 SIMULATION_DISABLED."
    ),
)
def scene_objects_create(model: SceneObjectRequest):
    """Создать объект сцены."""
    return create_scene_object(model)


@router.post(
    "/attach",
    response_model=OkResponse,
    summary="Прикрепить объект к инструменту",
    description="Прикрепляет существующий объект сцены к ссылке инструмента без дублирования в мире.",
)
def scene_attach(model: AttachRequest):
    """Прикрепить объект к инструменту."""
    return attach_scene_object(model)


@router.post(
    "/detach",
    response_model=OkResponse,
    summary="Освободить объект",
    description="Возвращает прикреплённый объект в мир и синхронизирует Gazebo и Planning Scene.",
)
def scene_detach(model: DetachRequest):
    """Освободить объект."""
    return detach_scene_object(model.id)


@router.post(
    "/collision",
    response_model=OkResponse,
    summary="Проверка коллизий пути TCP",
    description="Проверяет точки пути TCP с радиусом сферы на пересечение с согласованной сценой.",
)
def scene_collision(model: CollisionRequest):
    """Проверка коллизий пути TCP."""
    return check_scene_collision(model)


@router.put(
    "/objects/{object_id}",
    response_model=OkResponse,
    summary="Обновить объект сцены",
    description="Меняет позу или геометрию объекта и подтверждает согласованность сцены.",
)
def scene_object_update(object_id: str, model: SceneObjectRequest):
    """Обновить объект сцены."""
    return update_scene_object(object_id, model)


@router.delete(
    "/objects/{object_id}",
    response_model=OkResponse,
    summary="Удалить объект сцены",
    description="Удаляет объект из Gazebo и Planning Scene после подтверждения.",
)
def scene_object_delete(object_id: str):
    """Удалить объект сцены."""
    return delete_scene_object(object_id)
