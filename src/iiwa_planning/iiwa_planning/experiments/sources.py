"""Импорт внешних источников траекторий JSON/CSV и выбор источника.

Разбор переиспользует правила ``trajectory_store``: допустимые заголовки и
оси, строгий JSON, ошибки с номером строки, лимит размера. Оригинал файла
сохраняется без изменений, отсутствующие производные не заполняются нулями.
"""

from __future__ import annotations

import copy
import csv
import hashlib
import io
import json
import math
import threading
import time
import uuid
from types import SimpleNamespace
from pathlib import Path
from typing import Any, Optional

from .artifacts import ArtifactManager
from .contracts import ExperimentError
from .store import ExperimentStore
from .trajectory import generic_message_to_dict, trajectory_to_dict
from . import motion


DEFAULT_MAX_IMPORT_BYTES = 16 * 1024 * 1024

_LENGTH_UNITS = {
    "м": 1.0,
    "m": 1.0,
    "метр": 1.0,
    "метры": 1.0,
    "mm": 0.001,
    "мм": 0.001,
    "миллиметр": 0.001,
    "миллиметры": 0.001,
}


def _length_scale_from_units(units: Any) -> tuple[Optional[float], str]:
    """Возвращает заявленный масштаб длины в метры; без объявления — None."""
    if not isinstance(units, dict):
        return None, ""
    for key in ("length", "tcp_position", "position_length", "distance", "clearance"):
        if key in units:
            value = str(units.get(key) or "").strip().lower()
            if value not in _LENGTH_UNITS:
                raise ExperimentError(
                    "INVALID_IMPORT",
                    f"Недопустимая единица длины units.{key}: {units.get(key)!r} (ожидается м или мм)",
                    f"units.{key}",
                )
            return _LENGTH_UNITS[value], f"units.{key}={units.get(key)}"
    return None, ""


def _quaternion_order_from_payload(payload: dict, units: Any = None) -> tuple[Optional[str], str]:
    for source, name in ((payload, "quaternion_order"), (payload, "orientation_order")):
        if name in source and source.get(name) is not None:
            value = str(source.get(name) or "").strip().lower()
            if value not in ("xyzw", "wxyz"):
                raise ExperimentError(
                    "INVALID_IMPORT",
                    f"Недопустимый порядок кватерниона {name}: {source.get(name)!r} (ожидается xyzw или wxyz)",
                    name,
                )
            return value, f"{name}={value}"
    if isinstance(units, dict):
        for name in ("quaternion_order", "orientation_order"):
            if name in units and units.get(name) is not None:
                value = str(units.get(name) or "").strip().lower()
                if value not in ("xyzw", "wxyz"):
                    raise ExperimentError(
                        "INVALID_IMPORT",
                        f"Недопустимый порядок кватерниона units.{name}: {units.get(name)!r}",
                        f"units.{name}",
                    )
                return value, f"units.{name}={value}"
    return None, ""


def _optional_vector3(raw: Any) -> Optional[list[float]]:
    if raw is None:
        return None
    try:
        if isinstance(raw, dict):
            raw = [raw.get("x"), raw.get("y"), raw.get("z")]
        values = [float(item) for item in list(raw)[:3]]
    except Exception:
        return None
    if len(values) != 3 or any(not math.isfinite(item) for item in values):
        return None
    return values


def _optional_quaternion(raw: Any, order: Optional[str]) -> tuple[Optional[list[float]], str]:
    if raw is None:
        return None, ""
    if isinstance(raw, dict):
        if all(key in raw for key in ("x", "y", "z", "w")):
            values = [raw.get("x"), raw.get("y"), raw.get("z"), raw.get("w")]
        elif all(key in raw for key in ("qx", "qy", "qz", "qw")):
            values = [raw.get("qx"), raw.get("qy"), raw.get("qz"), raw.get("qw")]
        else:
            return None, "кватернион должен содержать x,y,z,w или qx,qy,qz,qw"
        try:
            numbers = [float(item) for item in values]
        except Exception:
            return None, "кватернион содержит нечисловое значение"
        return numbers, ""
    if isinstance(raw, (list, tuple)) and len(raw) == 4:
        if order is None:
            return None, "порядок кватерниона не заявлен (xyzw или wxyz)"
        try:
            numbers = [float(item) for item in raw]
        except Exception:
            return None, "кватернион содержит нечисловое значение"
        if order == "wxyz":
            numbers = [numbers[1], numbers[2], numbers[3], numbers[0]]
        return numbers, ""
    return None, "кватернион должен содержать четыре координаты"


def _extract_optional_channels_json(payload: dict, points: list) -> tuple[dict, dict]:
    units = payload.get("units")
    length_scale, length_source = _length_scale_from_units(units)
    order, order_source = _quaternion_order_from_payload(payload, units)
    channels_list = {
        "tcp_positions": [],
        "tcp_orientations": [],
        "clearance_m": [],
        "elbow_positions": [],
        "self_distances": [],
        "self_collisions": [],
    }
    reasons: dict[str, str] = {}
    any_channels = {
        "tcp_positions": False,
        "tcp_orientations": False,
        "clearance_m": False,
        "elbow_positions": False,
        "self_distances": False,
        "self_collisions": False,
    }
    for index, point in enumerate(points):
        point = point if isinstance(point, dict) else {}
        # Положения TCP.
        raw_tcp = None
        for key in ("tcp_position", "tcp_position_m", "tcp", "tool_position"):
            if key in point and point.get(key) is not None:
                raw_tcp = point.get(key)
                break
        tcp_value = _optional_vector3(raw_tcp) if raw_tcp is not None else None
        if tcp_value is not None:
            any_channels["tcp_positions"] = True
            if length_scale is None:
                reasons.setdefault(
                    "tcp_positions",
                    "единица длины не заявлена в units; канал положений TCP недоступен",
                )
                tcp_value = None
            else:
                tcp_value = [item * length_scale for item in tcp_value]
        channels_list["tcp_positions"].append(tcp_value)
        # Ориентация TCP.
        raw_orientation = None
        for key in ("tcp_orientation", "orientation", "quaternion", "quat", "tool_orientation"):
            if key in point and point.get(key) is not None:
                raw_orientation = point.get(key)
                break
        if raw_orientation is not None:
            any_channels["tcp_orientations"] = True
            quat, quat_reason = _optional_quaternion(raw_orientation, order)
            if quat is None:
                reasons.setdefault("tcp_orientations", quat_reason)
            channels_list["tcp_orientations"].append(quat)
        else:
            channels_list["tcp_orientations"].append(None)
        # Зазор окружения.
        raw_clearance = None
        for key in ("clearance_m", "distance_m", "environment_distance_m", "clearance"):
            if key in point and point.get(key) is not None:
                raw_clearance = point.get(key)
                break
        clearance_value = None
        if raw_clearance is not None:
            any_channels["clearance_m"] = True
            number = motion._finite(raw_clearance)
            if number is not None:
                if length_scale is None:
                    reasons.setdefault(
                        "clearance_m",
                        "единица длины не заявлена в units; зазор окружения недоступен",
                    )
                else:
                    clearance_value = number * length_scale
        channels_list["clearance_m"].append(clearance_value)
        # Координаты опоры joint4.
        raw_elbow = None
        for key in ("elbow_position_m", "joint4_position_m", "elbow_position", "joint4_position"):
            if key in point and point.get(key) is not None:
                raw_elbow = point.get(key)
                break
        elbow_value = _optional_vector3(raw_elbow) if raw_elbow is not None else None
        if elbow_value is not None:
            any_channels["elbow_positions"] = True
            if length_scale is None:
                reasons.setdefault(
                    "elbow_positions",
                    "единица длины не заявлена в units; координаты joint4 недоступны",
                )
                elbow_value = None
            else:
                elbow_value = [item * length_scale for item in elbow_value]
        channels_list["elbow_positions"].append(elbow_value)
        # Самоколлизии.
        raw_self_distance = None
        for key in ("self_distance_m", "self_collision_distance_m"):
            if key in point and point.get(key) is not None:
                raw_self_distance = point.get(key)
                break
        self_distance = None
        if raw_self_distance is not None:
            any_channels["self_distances"] = True
            number = motion._finite(raw_self_distance)
            if number is not None and length_scale is not None:
                self_distance = number * length_scale
        channels_list["self_distances"].append(self_distance)
        self_flag = point.get("self_collision")
        if self_flag is not None:
            any_channels["self_collisions"] = True
            channels_list["self_collisions"].append(bool(self_flag))
        else:
            channels_list["self_collisions"].append(None)
    channels = {
        name: values if any_channels[name] else None
        for name, values in channels_list.items()
    }
    metadata = {
        "units": {
            "length": length_source or None,
            "quaternion_order": order_source or order,
        },
        "channels": {
            name: {
                "available": bool(any_channels[name]) and name not in reasons,
                "reason": reasons.get(name, ""),
            }
            for name in channels_list
        },
    }
    return {key: value for key, value in channels.items() if value is not None}, metadata


def _extract_optional_channels_csv(content: str, points_count: int) -> tuple[dict, dict]:
    """Извлекает необязательные столбцы CSV с явными единицами в именах (*_m, qx…qw)."""
    reader = csv.reader(io.StringIO(str(content or "").lstrip("\ufeff")))
    try:
        headers = [str(item).strip() for item in next(reader)]
    except StopIteration:
        return {}, {"units": {}, "channels": {}}
    rows = [row for row in reader if any(str(cell).strip() for cell in row)]
    lower = {name.lower(): index for index, name in enumerate(headers)}

    def cell(row: list[str], *names: str) -> Optional[str]:
        for name in names:
            index = lower.get(name)
            if index is not None and index < len(row):
                value = str(row[index]).strip()
                if value != "":
                    return value
        return None

    def number(text: Optional[str]) -> Optional[float]:
        if text is None:
            return None
        try:
            value = float(text)
        except ValueError:
            return None
        return value if math.isfinite(value) else None

    channels_list = {
        "tcp_positions": [],
        "tcp_orientations": [],
        "clearance_m": [],
        "elbow_positions": [],
        "self_distances": [],
        "self_collisions": [],
    }
    any_channels = {name: False for name in channels_list}
    for row in rows[:points_count]:
        x, y, z = (number(cell(row, name)) for name in ("tcp_x_m", "tcp_y_m", "tcp_z_m"))
        tcp = [x, y, z] if None not in (x, y, z) else None
        if tcp is not None:
            any_channels["tcp_positions"] = True
        channels_list["tcp_positions"].append(tcp)
        qx, qy, qz, qw = (number(cell(row, name)) for name in ("tcp_qx", "tcp_qy", "tcp_qz", "tcp_qw"))
        quat = [qx, qy, qz, qw] if None not in (qx, qy, qz, qw) else None
        if quat is not None:
            any_channels["tcp_orientations"] = True
        channels_list["tcp_orientations"].append(quat)
        clearance = number(cell(row, "clearance_m"))
        if clearance is not None:
            any_channels["clearance_m"] = True
        channels_list["clearance_m"].append(clearance)
        ex, ey, ez = (number(cell(row, name)) for name in ("elbow_x_m", "elbow_y_m", "elbow_z_m"))
        elbow = [ex, ey, ez] if None not in (ex, ey, ez) else None
        if elbow is not None:
            any_channels["elbow_positions"] = True
        channels_list["elbow_positions"].append(elbow)
        self_distance = number(cell(row, "self_distance_m"))
        if self_distance is not None:
            any_channels["self_distances"] = True
        channels_list["self_distances"].append(self_distance)
        self_collision_text = cell(row, "self_collision")
        self_collision = None
        if self_collision_text is not None:
            self_collision = self_collision_text.lower() in ("1", "true", "да", "yes")
            any_channels["self_collisions"] = True
        channels_list["self_collisions"].append(self_collision)
    channels = {
        name: values if any_channels[name] else None
        for name, values in channels_list.items() if values
    }
    metadata = {
        "units": {"length": "_m columns", "quaternion_order": "xyzw"},
        "channels": {
            name: {"available": bool(any_channels[name]), "reason": ""}
            for name in channels_list
        },
    }
    return {key: value for key, value in channels.items() if value is not None}, metadata


def _validate_untrusted_links(value: Any, field: str = "metadata") -> None:
    """Запрещает внешние ссылки на геометрию в недоверенном импорте."""
    if isinstance(value, dict):
        for key, item in value.items():
            key_lower = str(key).lower()
            if key_lower in (
                "geometry_resources", "resources", "mesh", "meshes", "urdf", "mesh_path",
            ):
                _validate_untrusted_links(item, f"{field}.{key}")
            elif key_lower in ("uri", "filename", "url", "href", "path") and isinstance(item, str):
                text = item.strip().lower()
                if (
                    text.startswith(("http://", "https://", "file://", "package://", "data:"))
                    or item.startswith("/")
                    or ".." in Path(item).parts
                ):
                    raise ExperimentError(
                        "UNTRUSTED_RESOURCE",
                        f"Импорт не может ссылаться на внешний ресурс геометрии: {item}",
                        field,
                    )
            else:
                _validate_untrusted_links(item, f"{field}.{key}")
    elif isinstance(value, list):
        for index, item in enumerate(value):
            _validate_untrusted_links(item, f"{field}[{index}]")


def detect_format(content: str, fmt: Optional[str] = None) -> str:
    """Определяет формат по явному значению или началу содержимого."""
    if fmt:
        text = str(fmt).strip().lower().lstrip(".")
        if text in ("json",):
            return "json"
        if text in ("csv", "txt"):
            return "csv"
        raise ExperimentError("INVALID_IMPORT_FORMAT", f"Неизвестный формат импорта '{fmt}': допустимы JSON и CSV", "format")
    stripped = str(content or "").lstrip("\ufeff \t\r\n")
    return "json" if stripped.startswith(("{", "[")) else "csv"


def parse_source_content(
    content: str | bytes,
    *,
    fmt: Optional[str] = None,
    max_bytes: int = DEFAULT_MAX_IMPORT_BYTES,
    origin: str = "upload",
) -> dict:
    """Разбирает JSON/CSV, сохраняя оригинал и неизвестные производные."""
    if isinstance(content, bytes):
        raw_bytes = content
        try:
            text = content.decode("utf-8")
        except UnicodeDecodeError as exc:
            raise ExperimentError("INVALID_ENCODING", "Файл импорта должен быть в кодировке UTF-8", "file") from exc
    else:
        text = str(content)
        raw_bytes = text.encode("utf-8")
    limit = int(max_bytes)
    if limit > 0 and len(raw_bytes) > limit:
        raise ExperimentError(
            "IMPORT_TOO_LARGE",
            f"Размер файла импорта {len(raw_bytes)} байт превышает предел {limit} байт",
            "file",
        )
    format_name = detect_format(text, fmt)
    # Импорт ROS-модулей ленивый, чтобы проверка размера работала без ROS.
    try:
        from iiwa_planning import trajectory_store
    except Exception as exc:
        raise ExperimentError(
            "IMPORT_PARSER_UNAVAILABLE",
            f"Разбор траекторий недоступен: {exc}",
            "file",
        ) from exc
    try:
        if format_name == "csv":
            parsed = trajectory_store.parse_csv(text)
            channels, channel_metadata = _extract_optional_channels_csv(text, len(parsed.times))
        else:
            payload = json.loads(text)
            prepared = payload
            channels = {}
            channel_metadata = {}
            if isinstance(payload, dict):
                for key in ("geometry_resources", "resources", "meshes", "mesh", "urdf"):
                    if key in payload:
                        _validate_untrusted_links(payload[key], f"payload.{key}")
                points = payload.get("points")
                if isinstance(points, list) and points:
                    prepared = copy.deepcopy(payload)
                    normalized_points = []
                    parsed_times: list[float] = []
                    for index, point in enumerate(points):
                        if not isinstance(point, dict):
                            normalized_points.append(point)
                            parsed_times.append(0.0)
                            continue
                        time_value, reason, _code = motion.resolve_point_time(point, index)
                        if time_value is None:
                            raise ExperimentError(
                                "INVALID_IMPORT",
                                f"Точка {index}: {reason}",
                                f"point:{index}",
                            )
                        if time_value < 0.0:
                            raise ExperimentError(
                                "INVALID_IMPORT",
                                f"Точка {index}: отрицательное время {time_value!r} с",
                                f"point:{index}",
                            )
                        parsed_times.append(float(time_value))
                        point_copy = copy.deepcopy(point)
                        point_copy["time_from_start"] = float(time_value)
                        if "time_from_start_s" in point_copy:
                            point_copy["time_from_start_s"] = float(time_value)
                        normalized_points.append(point_copy)
                    prepared = copy.deepcopy(payload)
                    prepared["points"] = normalized_points
                    channels, channel_metadata = _extract_optional_channels_json(payload, points)
                    has_positions = any(
                        isinstance(point, dict) and "positions" in point
                        for point in points
                    )
                    if not has_positions:
                        if not channels:
                            raise ExperimentError(
                                "INVALID_IMPORT",
                                "Точка 1: в точке отсутствует список positions",
                                "file",
                            )
                        parsed = SimpleNamespace(
                            times=parsed_times,
                            positions=[],
                            velocities=[],
                            accelerations=[],
                            has_velocities=False,
                            has_accelerations=False,
                            source_lines=[index + 1 for index in range(len(points))],
                        )
                        prepared = None
            if prepared is not None:
                parsed = trajectory_store.parse_json(
                    json.dumps(prepared, ensure_ascii=False)
                )
    except ExperimentError:
        raise
    except trajectory_store.TrajectoryValidationError as exc:
        line = int(getattr(exc, "line", 0) or 0)
        reason = str(getattr(exc, "reason", str(exc)))
        message = f"Строка {line}: {reason}" if line > 0 else reason
        raise ExperimentError(
            str(getattr(exc, "code", "INVALID_IMPORT")),
            message,
            f"line:{line}" if line > 0 else "file",
        ) from exc
    except Exception as exc:
        raise ExperimentError("INVALID_IMPORT", f"Не удалось разобрать файл импорта: {exc}", "file") from exc
    has_velocities = bool(getattr(parsed, "has_velocities", False))
    has_accelerations = bool(getattr(parsed, "has_accelerations", False))
    unknown_derivatives = []
    if not list(getattr(parsed, "positions", []) or []):
        unknown_derivatives.append("positions")
    if not has_velocities:
        unknown_derivatives.append("velocities")
    if not has_accelerations:
        unknown_derivatives.append("accelerations")
    # Не сохраняем нулевые подстановки trajectory_store.ensure_shapes.
    velocities = None
    if has_velocities and getattr(parsed, "velocities", None):
        velocities = [[float(v) for v in row] for row in parsed.velocities]
    accelerations = None
    if has_accelerations and getattr(parsed, "accelerations", None):
        accelerations = [[float(v) for v in row] for row in parsed.accelerations]
    data = {
        "format": format_name,
        "original_content": text,
        "original_sha256": hashlib.sha256(raw_bytes).hexdigest(),
        "original_size": len(raw_bytes),
        "times": [float(v) for v in parsed.times],
        "positions": [[float(v) for v in row] for row in getattr(parsed, "positions", []) or []],
        "velocities": velocities,
        "accelerations": accelerations,
        "has_velocities": has_velocities,
        "has_accelerations": has_accelerations,
        "unknown_derivatives": unknown_derivatives,
        "channels": channels,
        "channel_metadata": channel_metadata,
        "source_lines": [int(v) for v in getattr(parsed, "source_lines", [])],
        "origin": str(origin),
        "provenance": {
            "confirmed": {"format": format_name, "size_bytes": len(raw_bytes)},
            "reported": {},
            "computed": {},
            "unknown": list(unknown_derivatives) + ["origin_scene_if_not_supplied"],
        },
        "analysis_scene": {"provided": False, "origin": "not_selected"},
        "origin_scene": {"provided": False, "origin": "not_selected"},
    }
    return data


def create_source(
    store: ExperimentStore,
    content: str | bytes,
    *,
    fmt: Optional[str] = None,
    origin: str = "upload",
    max_bytes: Optional[int] = None,
    analysis_scene: Optional[dict] = None,
    origin_scene: Optional[dict] = None,
    kind: str = "import",
    metadata: Optional[dict] = None,
) -> dict:
    """Создаёт независимый источник и архивирует оригинал без путей сервера."""
    limit = int(max_bytes if max_bytes is not None else store.max_import_bytes)
    parsed = parse_source_content(content, fmt=fmt, max_bytes=limit, origin=origin)
    source_id = f"src_{uuid.uuid4().hex[:12]}"
    original_text = parsed["original_content"]
    manager = ArtifactManager(store)
    try:
        published = manager.publish(
            source_id,
            "original",
            original_text.encode("utf-8"),
            name=f"original.{parsed['format']}",
            owner_type="source",
        )
        parsed["original_artifact"] = {
            "rel_path": published["rel_path"],
            "size": published["size"],
            "sha256": published["sha256"],
        }
    except Exception as exc:
        raise ExperimentError("EXPORT_FAILED", f"Не удалось сохранить оригинал импорта: {exc}", "file") from exc
    if analysis_scene is not None:
        parsed["analysis_scene"] = {
            "provided": True,
            "origin": "analysis_scene_separate_from_origin",
            "scene": copy.deepcopy(analysis_scene),
        }
    if origin_scene is not None:
        parsed["origin_scene"] = {
            "provided": True,
            "origin": "origin_scene",
            "scene": copy.deepcopy(origin_scene),
        }
    if metadata:
        _validate_untrusted_links(metadata, "metadata")
        parsed["metadata"] = copy.deepcopy(metadata)
    return store.save_source(
        source_id,
        kind,
        origin=origin,
        data=parsed,
        available=True,
        confirmed=parsed["provenance"]["confirmed"],
        reported=parsed["provenance"]["reported"],
        computed=parsed["provenance"]["computed"],
        unknown=parsed["provenance"]["unknown"],
    )


def parse_saved_source(source: dict) -> dict:
    """Возвращает точку доступа к сохранённым рядам без обращения к файлам сервера."""
    data = source.get("data") or {}
    return {
        "source_id": source["source_id"],
        "format": data.get("format"),
        "times": list(data.get("times") or []),
        "positions": copy.deepcopy(data.get("positions") or []),
        "velocities": copy.deepcopy(data.get("velocities")),
        "accelerations": copy.deepcopy(data.get("accelerations")),
        "channels": copy.deepcopy(data.get("channels") or {}),
        "channel_metadata": copy.deepcopy(data.get("channel_metadata") or {}),
        "has_velocities": bool(data.get("has_velocities", False)),
        "has_accelerations": bool(data.get("has_accelerations", False)),
        "unknown_derivatives": list(data.get("unknown_derivatives") or []),
        "original_sha256": data.get("original_sha256"),
        "analysis_scene": copy.deepcopy(data.get("analysis_scene")),
        "origin_scene": copy.deepcopy(data.get("origin_scene")),
        "provenance": {
            "confirmed": copy.deepcopy(source.get("confirmed") or {}),
            "reported": copy.deepcopy(source.get("reported") or {}),
            "computed": copy.deepcopy(source.get("computed") or {}),
            "unknown": list(source.get("unknown") or []),
        },
    }


def display_trajectory_to_capture(
    message: Any,
    *,
    capture_id: str,
    received_at: Optional[float] = None,
    publisher: str = "",
    publishers: Optional[list[str]] = None,
    self_published: bool = False,
) -> dict:
    """Сохраняет пассивный предпросмотр DisplayTrajectory со всеми сегментами."""
    raw = generic_message_to_dict(message)
    if not isinstance(raw, dict):
        raise ExperimentError("INVALID_CAPTURE", "Сообщение DisplayTrajectory должно быть объектом", "message")
    raw_segments = raw.get("trajectory") or raw.get("trajectories") or []
    if not isinstance(raw_segments, list):
        raise ExperimentError("INVALID_CAPTURE", "Поле trajectory должно быть списком сегментов", "trajectory")
    segments = []
    for index, segment in enumerate(raw_segments):
        try:
            record = trajectory_to_dict(segment, version="raw", source="rviz_preview")
        except Exception as exc:
            raise ExperimentError(
                "INVALID_CAPTURE",
                f"Сегмент {index} DisplayTrajectory не является корректной траекторией: {exc}",
                f"trajectory[{index}]",
            ) from exc
        record["segment_index"] = index
        segments.append(record)
    stamp = time.time() if received_at is None else float(received_at)
    sec = int(math.floor(stamp))
    nanosec = int(round((stamp - sec) * 1e9))
    if nanosec >= 1_000_000_000:
        sec += 1
        nanosec -= 1_000_000_000
    message_hash = hashlib.sha256(
        json.dumps(raw, ensure_ascii=False, sort_keys=True, default=str).encode("utf-8")
    ).hexdigest()
    publisher_name = str(publisher or raw.get("publisher") or raw.get("model_id") or "unknown")
    publisher_list = sorted({str(item) for item in (publishers or []) if str(item)})
    if publisher_name and publisher_name not in publisher_list:
        publisher_list.append(publisher_name)
        publisher_list.sort()
    if self_published:
        return {
            "ignored": True,
            "reason": "Собственная публикация исключена из захвата",
            "message_hash": message_hash,
            "capture_id": str(capture_id),
        }
    return {
        "capture_id": str(capture_id),
        "item_id": f"cap_item_{uuid.uuid4().hex[:12]}",
        "received_at": {"sec": sec, "nanosec": nanosec, "unix_s": stamp},
        "message_hash": message_hash,
        "publisher": publisher_name,
        "publishers": publisher_list,
        "publisher_ambiguous": len(publisher_list) > 1,
        "segments": segments,
        "segment_count": len(segments),
        "trajectory_start": copy.deepcopy(raw.get("trajectory_start")),
        "robot_model_name": str(raw.get("model_id") or raw.get("robot_model_name") or ""),
        "raw_message": copy.deepcopy(raw),
        "source": "display_planned_path",
        "settings": {
            "known": False,
            "reason": "Настройки RViz, запрос и время планирования не подтверждены без достоверной связи с сообщением",
            "algorithm": None,
            "planning_time_s": None,
            "scene": None,
        },
        "confirmed": {
            "source": publisher_name,
            "received_at": {"sec": sec, "nanosec": nanosec, "unix_s": stamp},
            "message_hash": message_hash,
            "segment_count": len(segments),
        },
        "unknown": [
            "algorithm", "planning_time_s", "scene", "request_settings", "rviz_selection",
        ],
        "raw_preserved": True,
    }


class CaptureRegistry:
    """Сеансы пассивного захвата DisplayTrajectory без ретроспективной доставки."""

    def __init__(self, *, clock: Optional[Any] = None):
        self.clock = clock or time.time
        self._lock = threading.RLock()
        self._sessions: dict[str, dict] = {}
        self._order: list[str] = []

    def open_session(self) -> dict:
        with self._lock:
            capture_id = f"cap_{uuid.uuid4().hex[:12]}"
            now = float(self.clock())
            self._sessions[capture_id] = {
                "capture_id": capture_id,
                "opened_at": now,
                "closed_at": None,
                "active": True,
                "items": [],
                "publishers": set(),
                "publisher_ambiguous": False,
                "received_before_open": 0,
            }
            self._order.append(capture_id)
            return {
                "success": True,
                "capture_id": capture_id,
                "state": "open",
                "active": True,
                "opened_at": now,
                "items": [],
            }

    def record(
        self,
        capture_id: str,
        message: Any,
        *,
        received_at: Optional[float] = None,
        publisher: str = "",
        publishers: Optional[list[str]] = None,
        self_published: bool = False,
    ) -> Optional[dict]:
        """Записывает новое сообщение только в открытый сеанс; старое игнорируется."""
        with self._lock:
            session = self._sessions.get(str(capture_id))
            if session is None:
                raise ExperimentError("CAPTURE_NOT_FOUND", f"Сеанс захвата '{capture_id}' не найден", "capture_id")
            if not session["active"] or session["closed_at"] is not None:
                return None
            now = float(self.clock())
            item = display_trajectory_to_capture(
                message,
                capture_id=capture_id,
                received_at=now if received_at is None else received_at,
                publisher=publisher,
                publishers=sorted(session["publishers"]) + list(publishers or []),
                self_published=self_published,
            )
            if item.get("ignored"):
                session["received_before_open"] += 1
                return None
            # Достоверной привязки к запросу нет: сохраняем только подтверждённые поля.
            session["items"].append(item)
            for name in item.get("publishers") or []:
                session["publishers"].add(str(name))
            session["publisher_ambiguous"] = len(session["publishers"]) > 1
            for existing in session["items"]:
                existing["publishers"] = sorted(session["publishers"])
                existing["publisher_ambiguous"] = len(session["publishers"]) > 1
            return copy.deepcopy(item)

    def list_sessions(self) -> list[dict]:
        with self._lock:
            return [
                {
                    "capture_id": session["capture_id"],
                    "active": bool(session["active"]),
                    "opened_at": session["opened_at"],
                    "closed_at": session["closed_at"],
                    "item_count": len(session["items"]),
                    "publisher_ambiguous": bool(session["publisher_ambiguous"]),
                }
                for session in (self._sessions[key] for key in self._order)
            ]

    def list_items(self, capture_id: str, *, after_index: int = 0) -> dict:
        with self._lock:
            session = self._sessions.get(str(capture_id))
            if session is None:
                raise ExperimentError("CAPTURE_NOT_FOUND", f"Сеанс захвата '{capture_id}' не найден", "capture_id")
            items = copy.deepcopy(session["items"][max(0, int(after_index)):])
            return {
                "success": True,
                "capture_id": str(capture_id),
                "active": bool(session["active"]),
                "closed": session["closed_at"] is not None,
                "opened_at": session["opened_at"],
                "closed_at": session["closed_at"],
                "item_count": len(session["items"]),
                "publishers": sorted(session["publishers"]),
                "publisher_ambiguous": bool(session["publisher_ambiguous"]),
                "items": items,
            }

    def select(
        self,
        capture_id: str,
        *,
        item_index: Optional[int] = None,
        item_id: Optional[str] = None,
        publisher: Optional[str] = None,
    ) -> dict:
        with self._lock:
            session = self._sessions.get(str(capture_id))
            if session is None:
                raise ExperimentError("CAPTURE_NOT_FOUND", f"Сеанс захвата '{capture_id}' не найден", "capture_id")
            selected = None
            for index, item in enumerate(session["items"]):
                if item_id is not None and item["item_id"] == str(item_id):
                    selected = item
                    break
                if item_index is not None and index == int(item_index):
                    selected = item
                    break
            if selected is None:
                raise ExperimentError("CAPTURE_ITEM_NOT_FOUND", "Указанный предпросмотр не найден в сеансе захвата", "item")
            publishers = sorted(session["publishers"] or set(selected.get("publishers") or []))
            if len(publishers) > 1:
                if not publisher:
                    raise ExperimentError(
                        "CAPTURE_PUBLISHER_AMBIGUOUS",
                        "Получены сообщения от нескольких издателей; укажите publisher явно",
                        "publisher",
                    )
                if str(publisher) not in publishers:
                    raise ExperimentError(
                        "CAPTURE_PUBLISHER_NOT_FOUND",
                        f"Издатель '{publisher}' не найден среди издателей сеанса: {', '.join(publishers)}",
                        "publisher",
                    )
            chosen = copy.deepcopy(selected)
            chosen["selected"] = True
            chosen["selected_publisher"] = str(publisher) if publisher else chosen.get("publisher")
            chosen["selected_at"] = float(self.clock())
            chosen["publisher_ambiguous"] = len(publishers) > 1
            chosen["publishers"] = publishers
            return chosen

    def close_session(self, capture_id: str) -> dict:
        with self._lock:
            session = self._sessions.get(str(capture_id))
            if session is None:
                raise ExperimentError("CAPTURE_NOT_FOUND", f"Сеанс захвата '{capture_id}' не найден", "capture_id")
            if session["active"]:
                session["active"] = False
                session["closed_at"] = float(self.clock())
            return {
                "success": True,
                "capture_id": str(capture_id),
                "state": "closed",
                "active": False,
                "closed_at": session["closed_at"],
                "item_count": len(session["items"]),
                "publisher_ambiguous": bool(session["publisher_ambiguous"]),
            }


__all__ = [
    "DEFAULT_MAX_IMPORT_BYTES",
    "detect_format",
    "parse_source_content",
    "create_source",
    "parse_saved_source",
    "display_trajectory_to_capture",
    "CaptureRegistry",
]
