"""Группы scene и scene-objects: объекты сцены, захват, освобождение и коллизии."""

from __future__ import annotations

from fastapi import APIRouter

from ..errors import ERROR_RESPONSES
from ..models import (
    AttachRequest,
    CollisionRequest,
    DetachRequest,
    OkResponse,
    SceneObjectPatchRequest,
    SceneObjectRequest,
)
from ..scene_ops import (
    attach_scene_object,
    check_scene_collision,
    create_scene_object,
    delete_scene_object,
    detach_scene_object,
    list_scene_objects,
    patch_scene_object,
    update_scene_object,
)

objects_router = APIRouter(
    tags=["scene-objects"],
    responses=ERROR_RESPONSES,
)

scene_router = APIRouter(
    tags=["scene"],
    responses=ERROR_RESPONSES,
)

router = APIRouter(prefix="/api/v1/scene")


@objects_router.get(
    "/objects",
    response_model=OkResponse,
    summary="Объекты сцены",
    description=(
        "Возвращает полный снимок управляемых объектов сцены с ревизией и эпохой мира. "
        "Работает в режимах simulation и real; в снимке поза объекта задана в кадре world "
        "с временем применённой позы и признаком collision_enabled."
    ),
)
def scene_objects():
    """Объекты сцены."""
    return list_scene_objects()


@objects_router.post(
    "/objects",
    response_model=OkResponse,
    summary="Создать объект сцены",
    description=(
        "Создаёт объект box/cylinder/sphere через /scene/create_object в режимах simulation и real; "
        "в симуляции объект также создаётся в Gazebo. Поза задаётся в метрах и углах ABC (ZYX) "
        "в радианах в системе frame_id на момент stamp; collision_enabled управляет учётом "
        "в MoveIt и контактах Gazebo; replace заменяет существующий объект с тем же id."
    ),
)
def scene_objects_create(model: SceneObjectRequest):
    """Создать объект сцены."""
    return create_scene_object(model)


@objects_router.put(
    "/objects/{object_id}",
    response_model=OkResponse,
    summary="Полностью заменить объект сцены",
    description=(
        "Полностью заменяет объект сцены через /scene/update_object с пустой маской полей: "
        "все свойства берутся из тела запроса, включая frame_id, stamp и collision_enabled; "
        "работает в simulation и real, в симуляции синхронизирует Gazebo."
    ),
)
def scene_object_update(object_id: str, model: SceneObjectRequest):
    """Полностью заменить объект сцены."""
    return update_scene_object(object_id, model)


@objects_router.patch(
    "/objects/{object_id}",
    response_model=OkResponse,
    summary="Частично изменить объект сцены",
    description=(
        "Частично изменяет только явно переданные поля объекта сцены: форму, размеры, позу, "
        "frame_id, stamp, is_static или collision_enabled; остальные свойства сохраняются. "
        "Изменение id и пустое тело запроса отклоняются 422. Работает в simulation и real, "
        "в симуляции синхронизирует Gazebo."
    ),
)
def scene_object_patch(object_id: str, model: SceneObjectPatchRequest):
    """Частично изменить объект сцены."""
    return patch_scene_object(object_id, model)


@objects_router.delete(
    "/objects/{object_id}",
    response_model=OkResponse,
    summary="Удалить объект сцены",
    description=(
        "Удаляет объект по id через /scene/delete_object после подтверждения в режимах "
        "simulation и real; в симуляции удаляет объект также из Gazebo."
    ),
)
def scene_object_delete(object_id: str):
    """Удалить объект сцены."""
    return delete_scene_object(object_id)


@scene_router.post(
    "/attach",
    response_model=OkResponse,
    summary="Прикрепить объект к инструменту",
    description=(
        "Прикрепляет существующий объект сцены к ссылке инструмента без дублирования в мире; "
        "захват учитывает collision_enabled и блокирует изменение или удаление до освобождения."
    ),
)
def scene_attach(model: AttachRequest):
    """Прикрепить объект к инструменту."""
    return attach_scene_object(model)


@scene_router.post(
    "/detach",
    response_model=OkResponse,
    summary="Освободить объект",
    description="Возвращает прикреплённый объект в мир и синхронизирует Gazebo и Planning Scene.",
)
def scene_detach(model: DetachRequest):
    """Освободить объект."""
    return detach_scene_object(model.id)


@scene_router.post(
    "/collision",
    response_model=OkResponse,
    summary="Проверка коллизий пути TCP",
    description=(
        "Проверяет точки пути TCP с радиусом сферы на пересечение с согласованной сценой; "
        "отключённые collision_enabled объекты исключаются из проверки."
    ),
)
def scene_collision(model: CollisionRequest):
    """Проверка коллизий пути TCP."""
    return check_scene_collision(model)


router.include_router(objects_router)
router.include_router(scene_router)
