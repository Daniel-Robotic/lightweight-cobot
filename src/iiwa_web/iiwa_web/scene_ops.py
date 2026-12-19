"""Общие операции сцены и симуляции через ROS-сервисы iiwa_simulation."""

from __future__ import annotations

from iiwa_msgs.msg import SceneObject
from iiwa_msgs.srv import (
    AttachObject,
    CheckCollision,
    CreateSceneObject,
    DeleteSceneObject,
    DetachObject,
    UpdateSceneObject,
)

from .api_common import (
    call_ros,
    ensure_response,
    pose_input_to_msg,
    scene_object_dict,
    simulation_status_dict,
    status_for_ros_code,
)
from .errors import ApiError

_SCENE_SERVICE_ERROR_STATUS = {
    "SIMULATION_DISABLED": 409,
    "STALE_SCENE_REVISION": 409,
    "STALE_SCENE_EPOCH": 409,
    "SCENE_INCONSISTENT": 409,
    "PATH_COLLISION": 409,
    "INVALID_OBJECT": 422,
    "INVALID_OBJECT_ID": 422,
    "INVALID_SHAPE": 422,
    "INVALID_DIMENSIONS": 422,
    "INVALID_POSE": 422,
    "INVALID_RADIUS": 422,
    "INVALID_PATH": 422,
    "RESERVED_OBJECT_ID": 422,
    "OBJECT_NOT_FOUND": 404,
    "OBJECT_ALREADY_EXISTS": 409,
    "OBJECT_ALREADY_ATTACHED": 409,
    "OBJECT_ATTACHED": 409,
    "OBJECT_NOT_ATTACHED": 409,
}


def scene_error(response, stage: str) -> ApiError:
    """Формирует ApiError по отрицательному ответу сервиса сцены."""
    code = str(getattr(response, "code", "") or "SCENE_ERROR")
    message = str(getattr(response, "message", "") or "")
    if not message:
        message = f"ROS-узел сцены отклонил операцию {stage}"
    if not any("\u0400" <= ch <= "\u04ff" for ch in message):
        message = f"ROS-узел сцены отклонил операцию {stage}: {message}"
    status = _SCENE_SERVICE_ERROR_STATUS.get(code)
    if status is None:
        status = status_for_ros_code(code, default=409)
    return ApiError(status, code, message)


def build_scene_object(model, object_id: str | None = None) -> SceneObject:
    """Строит SceneObject из схемы REST (SI, ABC радианы → кватернион)."""
    oid = str(object_id if object_id is not None else model.id).strip()
    if not oid:
        raise ApiError(422, "INVALID_OBJECT_ID", "Идентификатор объекта не может быть пустым")
    message = SceneObject()
    message.id = oid
    message.shape = str(model.shape)
    message.pose = pose_input_to_msg(model.pose)
    message.dimensions.x = float(model.dimensions.x)
    message.dimensions.y = float(model.dimensions.y)
    message.dimensions.z = float(model.dimensions.z)
    message.is_static = bool(model.is_static)
    message.attached = False
    message.link_name = ""
    return message


def create_scene_object(model, *, replace: bool | None = None) -> dict:
    """Создаёт объект в Gazebo и Planning Scene через /scene/create_object."""
    request = CreateSceneObject.Request()
    request.object = build_scene_object(model)
    request.replace = bool(model.replace if replace is None else replace)
    response = call_ros(
        CreateSceneObject, "/scene/create_object", request, timeout=25.0
    )
    if response is None:
        raise ApiError(503, "ROS_UNAVAILABLE", "ROS-узел сцены не вернул ответ")
    if not bool(response.success):
        raise scene_error(response, "создания объекта")
    return {
        "success": True,
        "message": str(response.message),
        "revision": int(response.revision),
        "epoch": int(response.epoch),
        "object": scene_object_dict(response.object),
        "status": simulation_status_dict(response.status),
    }


def update_scene_object(object_id: str, model) -> dict:
    """Обновляет объект через /scene/update_object."""
    if model.id and str(model.id) != str(object_id):
        raise ApiError(
            422,
            "INVALID_OBJECT_ID",
            "Идентификатор объекта в теле запроса не совпадает с идентификатором в пути",
        )
    request = UpdateSceneObject.Request()
    request.object = build_scene_object(model, object_id=object_id)
    response = call_ros(
        UpdateSceneObject, "/scene/update_object", request, timeout=25.0
    )
    if response is None:
        raise ApiError(503, "ROS_UNAVAILABLE", "ROS-узел сцены не вернул ответ")
    if not bool(response.success):
        raise scene_error(response, "обновления объекта")
    return {
        "success": True,
        "message": str(response.message),
        "revision": int(response.revision),
        "epoch": int(response.epoch),
        "object": scene_object_dict(response.object),
        "status": simulation_status_dict(response.status),
    }


def delete_scene_object(object_id: str) -> dict:
    """Удаляет объект через /scene/delete_object."""
    oid = str(object_id or "").strip()
    if not oid:
        raise ApiError(422, "INVALID_OBJECT_ID", "Идентификатор объекта не может быть пустым")
    request = DeleteSceneObject.Request()
    request.id = oid
    response = call_ros(DeleteSceneObject, "/scene/delete_object", request, timeout=20.0)
    if response is None:
        raise ApiError(503, "ROS_UNAVAILABLE", "ROS-узел сцены не вернул ответ")
    if not bool(response.success):
        raise scene_error(response, "удаления объекта")
    return {
        "success": True,
        "message": str(response.message),
        "id": oid,
        "revision": int(response.revision),
        "epoch": int(response.epoch),
        "status": simulation_status_dict(response.status),
    }


def attach_scene_object(model) -> dict:
    """Прикрепляет объект к инструменту через /scene/attach_object."""
    request = AttachObject.Request()
    request.id = str(model.id)
    request.link_name = str(model.link_name or "")
    request.use_relative_pose = bool(model.use_relative_pose)
    if model.relative_pose is not None:
        request.relative_pose = pose_input_to_msg(model.relative_pose)
    response = call_ros(AttachObject, "/scene/attach_object", request, timeout=25.0)
    if response is None:
        raise ApiError(503, "ROS_UNAVAILABLE", "ROS-узел сцены не вернул ответ")
    if not bool(response.success):
        raise scene_error(response, "захвата объекта")
    return {
        "success": True,
        "message": str(response.message),
        "revision": int(response.revision),
        "epoch": int(response.epoch),
        "object": scene_object_dict(response.object),
        "status": simulation_status_dict(response.status),
    }


def detach_scene_object(object_id: str) -> dict:
    """Освобождает объект через /scene/detach_object."""
    request = DetachObject.Request()
    request.id = str(object_id)
    response = call_ros(DetachObject, "/scene/detach_object", request, timeout=25.0)
    if response is None:
        raise ApiError(503, "ROS_UNAVAILABLE", "ROS-узел сцены не вернул ответ")
    if not bool(response.success):
        raise scene_error(response, "освобождения объекта")
    return {
        "success": True,
        "message": str(response.message),
        "revision": int(response.revision),
        "epoch": int(response.epoch),
        "object": scene_object_dict(response.object),
        "status": simulation_status_dict(response.status),
    }


def check_scene_collision(model) -> dict:
    """Проверяет путь TCP через /scene/check_collision."""
    request = CheckCollision.Request()
    request.expected_revision = int(model.expected_revision)
    request.expected_epoch = int(model.expected_epoch)
    request.poses = [pose_input_to_msg(item) for item in model.poses]
    request.radius = float(model.radius)
    response = call_ros(CheckCollision, "/scene/check_collision", request, timeout=15.0)
    if response is None:
        raise ApiError(503, "ROS_UNAVAILABLE", "ROS-узел сцены не вернул ответ")
    code = str(response.code or "")
    message = str(response.message or "")
    if code and code not in ("OK", "PATH_COLLISION"):
        raise scene_error(response, "проверки коллизий")
    return {
        "success": True,
        "valid": bool(response.valid),
        "collided": bool(response.collided),
        "code": code or "OK",
        "message": message,
        "collision_object_id": str(response.collision_object_id),
        "revision": int(response.revision),
        "epoch": int(response.epoch),
    }
