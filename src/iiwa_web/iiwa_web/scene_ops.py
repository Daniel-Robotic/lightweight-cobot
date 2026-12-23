"""Общие операции сцены через ROS-сервисы узла iiwa_scene."""

from __future__ import annotations

from iiwa_msgs.msg import SceneObject
from iiwa_msgs.srv import (
    AttachObject,
    CheckCollision,
    CreateSceneObject,
    DeleteSceneObject,
    DetachObject,
    GetScene,
    UpdateSceneObject,
)

from .api_common import (
    call_ros,
    ensure_response,
    pose_input_to_msg,
    scene_object_dict,
    scene_snapshot_dict,
    simulation_status_dict,
    status_for_ros_code,
)
from .errors import ApiError

_SCENE_SERVICE_ERROR_STATUS = {
    "SIMULATION_DISABLED": 409,
    "STALE_SCENE_REVISION": 409,
    "STALE_SCENE_EPOCH": 409,
    "SCENE_SYNCING": 409,
    "SCENE_INCONSISTENT": 409,
    "RESET_MOTION_ACTIVE": 409,
    "RESET_NOT_READY": 409,
    "RESET_IN_PROGRESS": 409,
    "INVALID_SCENE_VERSION": 409,
    "OBJECT_OBSERVATION_STALE": 409,
    "CONTROLLER_UNAVAILABLE": 503,
    "FEEDBACK_STALE": 409,
    "SCENE_EPOCH_UNAVAILABLE": 503,
    "SCENE_REVISION_EXHAUSTED": 503,
    "EPOCH_STORE_BUSY": 503,
    "EPOCH_STORE_CORRUPTED": 503,
    "EPOCH_STORE_IO": 503,
    "EPOCH_EXHAUSTED": 503,
    "TF_UNAVAILABLE": 409,
    "OBJECT_COLLISION_DISABLED": 409,
    "PATH_COLLISION": 409,
    "INVALID_OBJECT": 422,
    "INVALID_OBJECT_ID": 422,
    "INVALID_SHAPE": 422,
    "INVALID_DIMENSIONS": 422,
    "INVALID_POSE": 422,
    "INVALID_RADIUS": 422,
    "INVALID_PATH": 422,
    "UNKNOWN_FRAME": 422,
    "RESERVED_OBJECT_ID": 422,
    "OBJECT_NOT_FOUND": 404,
    "OBJECT_ALREADY_EXISTS": 409,
    "OBJECT_ALREADY_ATTACHED": 409,
    "OBJECT_ATTACHED": 409,
    "OBJECT_NOT_ATTACHED": 409,
    "PLANNING_SCENE_UNAVAILABLE": 503,
    "PLANNING_SCENE_FAILED": 409,
    "PLANNING_SCENE_CONFIRMATION_FAILED": 409,
    "SCENE_STATE_UNAVAILABLE": 503,
    "SCENE_INIT_FAILED": 503,
    "SCENE_INIT_TIMEOUT": 503,
    "BRIDGE_LOST": 503,
    "GAZEBO_UNAVAILABLE": 503,
    "ADAPTER_UNAVAILABLE": 503,
    "ADAPTER_COMMAND_FAILED": 503,
    "ADAPTER_CONFIRMATION_FAILED": 503,
    "ROS_UNAVAILABLE": 503,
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


def list_scene_objects() -> dict:
    """Читает полный снимок сцены через /scene/get_scene."""
    response = call_ros(GetScene, "/scene/get_scene", GetScene.Request(), timeout=10.0)
    ensure_response(response, stage="чтения сцены")
    snapshot = scene_snapshot_dict(response.snapshot)
    return {
        "success": True,
        "message": str(response.message),
        "snapshot": snapshot,
        "objects": snapshot["objects"],
        "revision": int(response.snapshot.revision),
        "epoch": int(response.snapshot.epoch),
        "consistent": bool(response.snapshot.consistent),
        "stale": bool(response.snapshot.stale),
    }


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
    frame_id = str(getattr(model, "frame_id", "world") or "world").strip() or "world"
    message.frame_id = frame_id
    stamp = getattr(model, "stamp", None)
    if stamp is not None:
        message.stamp.sec = int(getattr(stamp, "sec", 0))
        message.stamp.nanosec = int(getattr(stamp, "nanosec", 0))
    message.is_static = bool(model.is_static)
    message.collision_enabled = bool(getattr(model, "collision_enabled", True))
    message.attached = False
    message.link_name = ""
    return message


def create_scene_object(model, *, replace: bool | None = None) -> dict:
    """Создаёт объект сцены через /scene/create_object в simulation и real."""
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


def _scene_update_result(response, stage: str) -> dict:
    """Преобразует ответ /scene/update_object в JSON-словарь REST и MCP."""
    if response is None:
        raise ApiError(503, "ROS_UNAVAILABLE", "ROS-узел сцены не вернул ответ")
    if not bool(response.success):
        raise scene_error(response, stage)
    return {
        "success": True,
        "message": str(response.message),
        "revision": int(response.revision),
        "epoch": int(response.epoch),
        "object": scene_object_dict(response.object),
        "status": simulation_status_dict(response.status),
    }


def update_scene_object(object_id: str, model) -> dict:
    """Полностью заменяет объект сцены через /scene/update_object."""
    oid = str(object_id or "").strip()
    if not oid:
        raise ApiError(422, "INVALID_OBJECT_ID", "Идентификатор объекта не может быть пустым")
    if model.id and str(model.id) != oid:
        raise ApiError(
            422,
            "INVALID_OBJECT_ID",
            "Идентификатор объекта в теле запроса не совпадает с идентификатором в пути",
        )
    request = UpdateSceneObject.Request()
    request.object = build_scene_object(model, object_id=oid)
    request.field_mask = []
    response = call_ros(
        UpdateSceneObject, "/scene/update_object", request, timeout=25.0
    )
    return _scene_update_result(response, "обновления объекта")


_PATCH_FIELD_ORDER = (
    "shape",
    "dimensions",
    "pose",
    "frame_id",
    "stamp",
    "is_static",
    "collision_enabled",
)


def patch_scene_object(object_id: str, model) -> dict:
    """Частично изменяет объект сцены через /scene/update_object с field_mask."""
    oid = str(object_id or "").strip()
    if not oid:
        raise ApiError(422, "INVALID_OBJECT_ID", "Идентификатор объекта не может быть пустым")
    explicit = set(getattr(model, "model_fields_set", set()) or ())
    if "id" in explicit:
        if model.id is None or not str(model.id).strip():
            raise ApiError(
                422,
                "INVALID_OBJECT_ID",
                "Идентификатор объекта не может быть пустым и не может изменяться через PATCH",
            )
        if str(model.id).strip() != oid:
            raise ApiError(
                422,
                "INVALID_OBJECT_ID",
                "Изменение идентификатора объекта запрещено: идентификатор в теле не совпадает с путём",
            )
    present = explicit & set(_PATCH_FIELD_ORDER)
    if not present:
        raise ApiError(
            422,
            "INVALID_OBJECT",
            "Пустое изменение объекта: укажите хотя бы одно изменяемое поле",
        )
    if ("frame_id" in present or "stamp" in present) and "pose" not in present:
        raise ApiError(
            422,
            "INVALID_OBJECT",
            "Поля frame_id и stamp изменяются только вместе с полем pose",
        )
    for name in present:
        if getattr(model, name) is None:
            raise ApiError(
                422,
                "INVALID_OBJECT",
                f"Поле '{name}' не может быть пустым при частичном изменении объекта",
            )
    request = UpdateSceneObject.Request()
    obj = request.object
    obj.id = oid
    if "shape" in present:
        obj.shape = str(model.shape)
    if "dimensions" in present:
        obj.dimensions.x = float(model.dimensions.x)
        obj.dimensions.y = float(model.dimensions.y)
        obj.dimensions.z = float(model.dimensions.z)
    if "frame_id" in present:
        frame_id = str(model.frame_id or "world").strip() or "world"
        obj.frame_id = frame_id
    if "pose" in present:
        if "frame_id" not in present:
            obj.frame_id = "world"
        obj.pose = pose_input_to_msg(model.pose)
    if "stamp" in present:
        obj.stamp.sec = int(model.stamp.sec)
        obj.stamp.nanosec = int(model.stamp.nanosec)
    if "is_static" in present:
        obj.is_static = bool(model.is_static)
    if "collision_enabled" in present:
        obj.collision_enabled = bool(model.collision_enabled)
    request.field_mask = [name for name in _PATCH_FIELD_ORDER if name in present]
    response = call_ros(
        UpdateSceneObject, "/scene/update_object", request, timeout=25.0
    )
    return _scene_update_result(response, "частичного изменения объекта")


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
