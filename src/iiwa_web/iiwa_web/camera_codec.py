"""Кодирование кадров камер для REST и WebSocket /api/v1/ws.

RGB кодируется в PNG, глубина 32FC1 передаётся как float32 little-endian
в метрах, облако точек — как XYZ float32 little-endian в метрах. Каждый
кадр содержит метку времени, frame_id, размеры, кодировку и описание
порядка байтов.
"""

from __future__ import annotations

import base64
import struct
import zlib
from typing import Any

import numpy as np

from .api_common import stamp_seconds, time_to_dict


def png_from_rgb8(data: bytes, width: int, height: int) -> bytes:
    """Кодирует массив RGB8 в PNG стандартными средствами Python."""
    if width <= 0 or height <= 0:
        raise ValueError("Некорректные размеры изображения для PNG")
    row_bytes = width * 3
    expected = row_bytes * height
    if len(data) != expected:
        raise ValueError(
            f"Размер RGB {len(data)} байт не совпадает с {width}x{height}x3={expected}"
        )
    raw = bytearray()
    for row in range(height):
        start = row * row_bytes
        raw.append(0)
        raw.extend(data[start:start + row_bytes])

    def chunk(tag: bytes, payload: bytes) -> bytes:
        return (
            struct.pack(">I", len(payload))
            + tag
            + payload
            + struct.pack(">I", zlib.crc32(tag + payload) & 0xFFFFFFFF)
        )

    header = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    return (
        b"\x89PNG\r\n\x1a\n"
        + chunk(b"IHDR", header)
        + chunk(b"IDAT", zlib.compress(bytes(raw), 6))
        + chunk(b"IEND", b"")
    )


def image_to_png_bytes(msg) -> tuple[bytes, int, int, str]:
    """Преобразует sensor_msgs/Image rgb8/bgr8 в PNG и возвращает размеры."""
    width = int(msg.width)
    height = int(msg.height)
    encoding = str(msg.encoding or "").lower()
    raw = bytes(msg.data)
    if encoding == "rgb8":
        data = raw
    elif encoding == "bgr8":
        arr = np.frombuffer(raw, dtype=np.uint8)
        if arr.size != width * height * 3:
            raise ValueError(
                f"Размер BGR {arr.size} байт не совпадает с {width}x{height}x3"
            )
        data = arr.reshape(height, width, 3)[:, :, ::-1].tobytes()
    else:
        raise ValueError(f"Неподдерживаемая кодировка RGB-кадра: '{msg.encoding}'")
    return png_from_rgb8(data, width, height), width, height, "png"


def rgb_frame(msg, camera_id: str) -> dict[str, Any]:
    """Кадр RGB в формате PNG с метаданными и base64-строкой."""
    png, width, height, encoding = image_to_png_bytes(msg)
    header = getattr(msg, "header", None)
    stamp = getattr(header, "stamp", None)
    frame_id = str(getattr(header, "frame_id", "") or "")
    return {
        "type": "frame",
        "camera_id": str(camera_id),
        "stream": "rgb",
        "stamp": stamp_seconds(stamp) if stamp is not None else 0.0,
        "stamp_raw": time_to_dict(stamp) if stamp is not None else {"sec": 0, "nanosec": 0},
        "frame_id": frame_id,
        "width": int(width),
        "height": int(height),
        "encoding": encoding,
        "mime": "image/png",
        "channels": 3,
        "data": base64.b64encode(png).decode("ascii"),
    }


def depth_frame(msg, camera_id: str) -> dict[str, Any]:
    """Кадр глубины float32 little-endian в метрах с описанием порядка байтов."""
    encoding = str(msg.encoding or "")
    if encoding not in ("32FC1", "FLOAT32", "float32"):
        raise ValueError(f"Неподдерживаемая кодировка глубины: '{encoding}'")
    width = int(msg.width)
    height = int(msg.height)
    raw = bytes(msg.data)
    expected = width * height * 4
    if len(raw) != expected:
        raise ValueError(
            f"Размер глубины {len(raw)} байт не совпадает с {width}x{height}x4={expected}"
        )
    if bool(getattr(msg, "is_bigendian", 0)):
        arr = np.frombuffer(raw, dtype=">f4").astype("<f4")
        raw = arr.tobytes(order="C")
    header = getattr(msg, "header", None)
    stamp = getattr(header, "stamp", None)
    frame_id = str(getattr(header, "frame_id", "") or "")
    return {
        "type": "frame",
        "camera_id": str(camera_id),
        "stream": "depth",
        "stamp": stamp_seconds(stamp) if stamp is not None else 0.0,
        "stamp_raw": time_to_dict(stamp) if stamp is not None else {"sec": 0, "nanosec": 0},
        "frame_id": frame_id,
        "width": width,
        "height": height,
        "encoding": "float32le",
        "byte_order": "little-endian",
        "units": "m",
        "step": width * 4,
        "data": base64.b64encode(raw).decode("ascii"),
    }


def points_frame(msg, camera_id: str) -> dict[str, Any]:
    """Облако точек XYZ float32 little-endian в метрах."""
    fields = [
        {
            "name": str(field.name),
            "offset": int(field.offset),
            "datatype": int(field.datatype),
            "count": int(field.count),
        }
        for field in getattr(msg, "fields", [])
    ]
    width = int(msg.width)
    height = int(msg.height)
    point_step = int(msg.point_step)
    row_step = int(msg.row_step)
    raw = bytes(msg.data)
    expected = height * row_step
    if len(raw) != expected:
        raise ValueError(
            f"Размер облака точек {len(raw)} байт не совпадает с {height}x{row_step}={expected}"
        )
    names = [item["name"] for item in fields]
    xyz = names[:3] == ["x", "y", "z"] and all(
        item["datatype"] == 7 and item["count"] == 1 for item in fields[:3]
    )
    if not xyz:
        raise ValueError(
            "Облако точек должно содержать в начале поля XYZ типа FLOAT32"
        )
    if bool(getattr(msg, "is_bigendian", False)):
        if point_step % 4 != 0:
            raise ValueError("Некорректный point_step для обмена порядка байтов")
        arr = np.frombuffer(raw, dtype=">f4").astype("<f4")
        raw = arr.tobytes(order="C")
    header = getattr(msg, "header", None)
    stamp = getattr(header, "stamp", None)
    frame_id = str(getattr(header, "frame_id", "") or "")
    return {
        "type": "frame",
        "camera_id": str(camera_id),
        "stream": "points",
        "stamp": stamp_seconds(stamp) if stamp is not None else 0.0,
        "stamp_raw": time_to_dict(stamp) if stamp is not None else {"sec": 0, "nanosec": 0},
        "frame_id": frame_id,
        "width": width,
        "height": height,
        "point_step": point_step,
        "row_step": row_step,
        "is_dense": bool(getattr(msg, "is_dense", False)),
        "encoding": "xyz_float32le",
        "byte_order": "little-endian",
        "units": "m",
        "fields": fields,
        "data": base64.b64encode(raw).decode("ascii"),
    }


def camera_info_dict(msg) -> dict[str, Any]:
    """CameraInfo → JSON-словарь."""
    header = getattr(msg, "header", None)
    stamp = getattr(header, "stamp", None)
    return {
        "type": "frame",
        "stream": "info",
        "stamp": stamp_seconds(stamp) if stamp is not None else 0.0,
        "stamp_raw": time_to_dict(stamp) if stamp is not None else {"sec": 0, "nanosec": 0},
        "frame_id": str(getattr(header, "frame_id", "") or ""),
        "width": int(msg.width),
        "height": int(msg.height),
        "distortion_model": str(msg.distortion_model),
        "d": [float(v) for v in msg.d],
        "k": [float(v) for v in msg.k],
        "r": [float(v) for v in msg.r],
        "p": [float(v) for v in msg.p],
    }


def frame_dict_for_stream(stream: str, msg, camera_id: str) -> dict[str, Any]:
    """Диспетчер кодирования кадра по имени потока камеры."""
    if stream == "rgb":
        return rgb_frame(msg, camera_id)
    if stream == "depth":
        return depth_frame(msg, camera_id)
    if stream == "points":
        return points_frame(msg, camera_id)
    if stream == "info":
        return camera_info_dict(msg)
    raise ValueError(f"Неизвестный поток камеры: '{stream}'")
