"""Группа cameras: список, статус, кадры RGB/глубины/точек, CameraInfo, поза и управление."""

from __future__ import annotations

import time
from typing import Optional

from fastapi import APIRouter, Query
from iiwa_msgs.srv import ControlCamera
from sensor_msgs.msg import CameraInfo, Image, PointCloud2

from ..api_common import call_ros, transform_fields
from ..camera_codec import camera_info_dict, depth_frame, points_frame, rgb_frame
from ..config_loader import load_camera_profiles
from ..errors import ApiError, ERROR_RESPONSES
from ..models import CameraControlRequest, OkResponse
from ..ros_node import TransformLookupError, get_bridge

router = APIRouter(
    prefix="/api/v1/cameras",
    tags=["cameras"],
    responses=ERROR_RESPONSES,
)

_STREAM_TYPES = {
    "rgb": (Image, "rgb"),
    "depth": (Image, "depth"),
    "points": (PointCloud2, "points"),
    "info": (CameraInfo, "camera_info"),
}


def _profile_map() -> dict[str, dict]:
    """Профили камер из iiwa_config по идентификатору."""
    return {
        str(item.get("id")): item
        for item in load_camera_profiles()
        if item.get("id")
    }


def _control_camera(camera_id: str, operation: str) -> ControlCamera.Response:
    """Вызывает /cameras/control и возвращает ответ сервиса."""
    request = ControlCamera.Request()
    request.id = str(camera_id)
    request.operation = str(operation)
    response = call_ros(ControlCamera, "/cameras/control", request, timeout=5.0)
    if response is None:
        raise ApiError(503, "ROS_UNAVAILABLE", "ROS-узел камер не вернул ответ")
    return response


def _camera_status_or_raise(camera_id: str):
    """Статус камеры; неизвестная камера — 404 CAMERA_NOT_FOUND."""
    response = _control_camera(camera_id, "status")
    if not bool(response.success):
        code = str(response.code or "CAMERA_ERROR")
        message = str(response.message or "Камера недоступна")
        if not any("\u0400" <= ch <= "\u04ff" for ch in message):
            message = "Камера недоступна: " + message
        if code == "CAMERA_NOT_FOUND":
            raise ApiError(404, code, message)
        raise ApiError(409 if code == "INVALID_OPERATION" else 503, code, message)
    return response


def _ensure_stream_available(camera_id: str, stream: str) -> None:
    """Проверяет наличие камеры, её включённость и доступность потока."""
    response = _camera_status_or_raise(camera_id)
    if not bool(response.enabled):
        raise ApiError(
            409,
            "CAMERA_DISABLED",
            f"Камера '{camera_id}' выключена: поток '{stream}' недоступен",
        )
    if stream == "points" and not bool(response.points_enabled):
        raise ApiError(
            409,
            "STREAM_DISABLED",
            f"Поток облака точек камеры '{camera_id}' выключен",
        )


def _discover_camera_ids() -> list[str]:
    """Идентификаторы камер из профилей iiwa_config и публичного графа ROS."""
    ids = set(_profile_map().keys())
    for topic, _types in get_bridge().topic_names_and_types():
        prefix = "/cameras/"
        if not topic.startswith(prefix):
            continue
        parts = topic[len(prefix):].split("/")
        if len(parts) >= 2 and parts[0]:
            ids.add(parts[0])
    return sorted(ids)


def _latest_ros_message(camera_id: str, stream: str):
    """Возвращает свежее сообщение потока камеры или поднимает 503."""
    if stream not in _STREAM_TYPES:
        raise ApiError(
            422,
            "INVALID_STREAM",
            "Допустимые потоки камеры: rgb, depth, points, info",
        )
    _ensure_stream_available(camera_id, stream)
    msg_type, suffix = _STREAM_TYPES[stream]
    topic = f"/cameras/{camera_id}/{suffix}"
    bridge = get_bridge()
    bridge.subscribe(topic, msg_type)
    entry = bridge.get_latest_entry(topic)
    now = time.monotonic()
    if entry is not None and now - float(entry[1]) <= 1.5:
        return entry[0]
    after_sequence = int(entry[2]) if entry is not None else 0
    message = bridge.wait_for_message(topic, 5.0, after_sequence=after_sequence)
    if message is None:
        raise ApiError(
            503,
            "CAMERA_DATA_UNAVAILABLE",
            f"Нет свежих данных потока '{stream}' камеры '{camera_id}' за 5 с",
        )
    return message


def _frame_response(camera_id: str, stream: str) -> dict:
    """Сериализует последний кадр потока в JSON с base64-данными."""
    if stream not in _STREAM_TYPES:
        raise ApiError(
            422,
            "INVALID_STREAM",
            "Допустимые потоки камеры: rgb, depth, points, info",
        )
    message = _latest_ros_message(camera_id, stream)
    try:
        if stream == "rgb":
            frame = rgb_frame(message, camera_id)
        elif stream == "depth":
            frame = depth_frame(message, camera_id)
        elif stream == "points":
            frame = points_frame(message, camera_id)
        else:
            frame = camera_info_dict(message)
    except Exception as exc:
        raise ApiError(
            503,
            "CAMERA_FRAME_ERROR",
            f"Не удалось закодировать кадр '{stream}' камеры '{camera_id}': {exc}",
        ) from exc
    return {
        "success": True,
        "message": f"Кадр '{stream}' камеры '{camera_id}' получен",
        **frame,
    }


@router.get(
    "",
    response_model=OkResponse,
    summary="Список камер",
    description="Возвращает настроенные и доступные камеры с признаками включения и потока точек.",
)
def cameras_list():
    """Список камер."""
    profiles = _profile_map()
    items = []
    for camera_id in _discover_camera_ids():
        try:
            response = _control_camera(camera_id, "status")
            status_ok = bool(response.success)
            code = str(response.code)
            message = str(response.message)
        except ApiError as exc:
            if exc.code == "ROS_UNAVAILABLE":
                raise
            status_ok = False
            code = exc.code
            message = exc.message
        item = {
            "id": camera_id,
            "available": bool(status_ok),
            "enabled": bool(getattr(response, "enabled", False)) if status_ok else False,
            "points_enabled": bool(getattr(response, "points_enabled", False))
            if status_ok
            else False,
            "code": code,
            "message": message,
        }
        profile = profiles.get(camera_id)
        if profile:
            item["description"] = str(profile.get("description", ""))
            item["optical_frame"] = str(profile.get("optical_frame", ""))
            camera = profile.get("camera", {}) if isinstance(profile.get("camera"), dict) else {}
            item["width"] = int(camera.get("width", 0) or 0)
            item["height"] = int(camera.get("height", 0) or 0)
        items.append(item)
    return {
        "success": True,
        "message": f"Получено камер: {len(items)}",
        "count": len(items),
        "cameras": items,
    }


@router.get(
    "/{camera_id}/status",
    response_model=OkResponse,
    summary="Статус камеры",
    description="Возвращает включённость камеры и независимый признак потока облака точек.",
)
def camera_status(camera_id: str):
    """Статус камеры."""
    response = _camera_status_or_raise(camera_id)
    profile = _profile_map().get(camera_id, {})
    return {
        "success": True,
        "message": str(response.message),
        "id": str(camera_id),
        "enabled": bool(response.enabled),
        "points_enabled": bool(response.points_enabled),
        "available": True,
        "code": str(response.code),
        "optical_frame": str(profile.get("optical_frame", "")),
        "points_topic": f"/cameras/{camera_id}/points",
        "rgb_topic": f"/cameras/{camera_id}/rgb",
        "depth_topic": f"/cameras/{camera_id}/depth",
        "info_topic": f"/cameras/{camera_id}/camera_info",
    }


@router.get(
    "/{camera_id}/rgb",
    response_model=OkResponse,
    summary="Кадр RGB камеры",
    description="Возвращает свежий RGB-кадр в PNG (base64) с меткой времени, frame_id, размером и кодировкой.",
)
def camera_rgb(camera_id: str):
    """Кадр RGB камеры."""
    return _frame_response(camera_id, "rgb")


@router.get(
    "/{camera_id}/depth",
    response_model=OkResponse,
    summary="Кадр глубины камеры",
    description="Возвращает глубину float32 little-endian в метрах с frame_id, размером и порядком байтов.",
)
def camera_depth(camera_id: str):
    """Кадр глубины камеры."""
    return _frame_response(camera_id, "depth")


@router.get(
    "/{camera_id}/points",
    response_model=OkResponse,
    summary="Облако точек камеры",
    description="Возвращает облако XYZ float32 little-endian в метрах; при выключенном потоке — 409 STREAM_DISABLED.",
)
def camera_points(camera_id: str):
    """Облако точек камеры."""
    return _frame_response(camera_id, "points")


@router.get(
    "/{camera_id}/info",
    response_model=OkResponse,
    summary="CameraInfo камеры",
    description="Возвращает калибровку камеры: модель дисторсии, матрицы K, R, P и frame_id.",
)
def camera_info(camera_id: str):
    """CameraInfo камеры."""
    return _frame_response(camera_id, "info")


@router.get(
    "/{camera_id}/pose",
    response_model=OkResponse,
    summary="Поза оптического кадра камеры",
    description="Возвращает TF-преобразование от parent_frame к оптическому кадру камеры.",
)
def camera_pose(
    camera_id: str,
    parent_frame: str = Query("world", description="Родительский фрейм TF"),
):
    """Поза оптического кадра камеры."""
    _camera_status_or_raise(camera_id)
    profile = _profile_map().get(camera_id)
    optical_frame = str(profile.get("optical_frame", "") if profile else "")
    if not optical_frame:
        try:
            info_msg = _latest_ros_message(camera_id, "info")
            optical_frame = str(info_msg.header.frame_id)
        except ApiError:
            optical_frame = ""
    if not optical_frame:
        raise ApiError(
            404,
            "CAMERA_FRAME_UNKNOWN",
            f"Оптический кадр камеры '{camera_id}' не найден в профиле и CameraInfo",
        )
    bridge = get_bridge()
    try:
        transform = bridge.lookup_transform(parent_frame, optical_frame, timeout=3.0)
    except TransformLookupError as exc:
        raise ApiError(404, "TF_UNAVAILABLE", str(exc)) from exc
    stamp = getattr(getattr(transform, "header", None), "stamp", None)
    fields = transform_fields(
        transform.transform, parent_frame, optical_frame, stamp
    )
    return {
        "success": True,
        "message": f"Поза камеры '{camera_id}' получена",
        "camera_id": str(camera_id),
        "optical_frame": optical_frame,
        **fields,
    }


@router.post(
    "/{camera_id}/enable",
    response_model=OkResponse,
    summary="Включить камеру",
    description="Включает камеру и при необходимости независимо включает или выключает поток облака точек.",
)
def camera_enable(
    camera_id: str, model: Optional[CameraControlRequest] = None
):
    """Включить камеру."""
    response = _control_camera(camera_id, "enable")
    if not bool(response.success):
        if str(response.code) == "CAMERA_NOT_FOUND":
            raise ApiError(404, str(response.code), str(response.message))
        raise ApiError(409, str(response.code), str(response.message))
    if model is not None and model.points_enabled is not None:
        operation = "enable_points" if bool(model.points_enabled) else "disable_points"
        response = _control_camera(camera_id, operation)
        if not bool(response.success):
            raise ApiError(409, str(response.code), str(response.message))
    return {
        "success": True,
        "message": str(response.message),
        "id": str(camera_id),
        "enabled": bool(response.enabled),
        "points_enabled": bool(response.points_enabled),
    }


@router.post(
    "/{camera_id}/disable",
    response_model=OkResponse,
    summary="Выключить камеру",
    description="Выключает камеру и освобождает её публикаторы; потоки становятся недоступны с 409 CAMERA_DISABLED.",
)
def camera_disable(
    camera_id: str, model: Optional[CameraControlRequest] = None
):
    """Выключить камеру."""
    response = _control_camera(camera_id, "disable")
    if not bool(response.success):
        if str(response.code) == "CAMERA_NOT_FOUND":
            raise ApiError(404, str(response.code), str(response.message))
        raise ApiError(409, str(response.code), str(response.message))
    return {
        "success": True,
        "message": str(response.message),
        "id": str(camera_id),
        "enabled": bool(response.enabled),
        "points_enabled": bool(response.points_enabled),
    }
