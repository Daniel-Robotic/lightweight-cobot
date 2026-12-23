"""Сохранение исходного ответа MoveIt и отдельной нормализованной версии.

Модуль не зависит от ROS-узлов: он принимает сообщение RobotTrajectory или
его словарное представление, сохраняет все исходные поля ROS, канонический
порядок суставов joint1…joint7 и обратимые временные метки секунд/наносекунд.
Нормализация TOTG выполняется отдельно и никогда не перезаписывает raw.
"""

from __future__ import annotations

import copy
import array
import csv
import io
import json
import math
from typing import Any, Callable, Optional

from .contracts import ExperimentError


JOINT_NAMES = tuple(f"joint{i}" for i in range(1, 8))
TRAJECTORY_SCHEMA = "iiwa-trajectory-v1"


def _primitive(value: Any) -> Any:
    if value is None or isinstance(value, (str, bool, int)):
        return value
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ExperimentError("INVALID_TRAJECTORY", "Траектория содержит NaN или Inf")
        return float(value)
    if isinstance(value, (bytes, bytearray)):
        return {"base64_bytes": bytes(value).hex(), "size": len(value)}
    try:
        import numpy as np

        if isinstance(value, np.generic):
            return _primitive(value.item())
        if isinstance(value, np.ndarray):
            return [_primitive(item) for item in value.tolist()]
    except Exception:
        pass
    return None


def generic_message_to_dict(value: Any) -> Any:
    """Рекурсивно превращает ROS-сообщение или словарь в сохраняемый словарь."""
    if value is None or isinstance(value, (str, bool, int, float, bytes, bytearray)):
        return _primitive(value)
    primitive = _primitive(value)
    if primitive is not None:
        return primitive
    if isinstance(value, dict):
        return {str(key): generic_message_to_dict(item) for key, item in value.items()}
    if isinstance(value, (list, tuple, array.array)):
        return [generic_message_to_dict(item) for item in value]
    fields = getattr(value, "get_fields_and_field_types", None)
    if callable(fields):
        result = {}
        for name in fields():
            try:
                result[str(name)] = generic_message_to_dict(getattr(value, name))
            except Exception:
                result[str(name)] = None
        return result
    try:
        return {str(key): generic_message_to_dict(item) for key, item in vars(value).items()}
    except Exception:
        return str(value)


def _duration_dict(value: Any) -> dict:
    """Возвращает точные секунды и наносекунды Duration/Time."""
    if isinstance(value, dict):
        return {
            "sec": int(value.get("sec", 0)),
            "nanosec": int(value.get("nanosec", value.get("nsec", 0))),
        }
    return {
        "sec": int(getattr(value, "sec", 0)),
        "nanosec": int(getattr(value, "nanosec", getattr(value, "nsec", 0))),
    }


def _seconds(parts: dict) -> float:
    return float(parts["sec"]) + float(parts["nanosec"]) * 1e-9


def _trajectory_container(value: Any) -> tuple[list[str], list[Any], dict]:
    """Извлекает имена суставов, точки и исходные поля траектории."""
    raw = generic_message_to_dict(value)
    if not isinstance(raw, dict):
        raise ExperimentError("INVALID_TRAJECTORY", "Траектория должна быть сообщением или словарём")
    if isinstance(raw.get("joint_trajectory"), dict):
        joint = raw["joint_trajectory"]
        names = [str(item) for item in joint.get("joint_names") or []]
        points = list(joint.get("points") or [])
        return names, points, raw
    if "points" in raw:
        names = [str(item) for item in raw.get("joint_names") or []]
        points = list(raw.get("points") or [])
        return names, points, raw
    raise ExperimentError("INVALID_TRAJECTORY", "В траектории отсутствует joint_trajectory с точками")


def _ordered_indices(names: list[str]) -> list[int]:
    """Возвращает индексы столбцов в каноническом порядке joint1…joint7."""
    if not names:
        return list(range(7))
    if len(names) != 7:
        raise ExperimentError(
            "INVALID_JOINT_ORDER",
            f"Траектория должна содержать семь суставов, получено {len(names)}: {names}",
        )
    if set(names) == set(JOINT_NAMES):
        return [names.index(name) for name in JOINT_NAMES]
    # Имена без явного порядка допускаются только при полном совпадении набора.
    raise ExperimentError(
        "INVALID_JOINT_ORDER",
        "Порядок и имена суставов не соответствуют joint1…joint7: " + ", ".join(names),
    )


def _vector(value: Any, indices: list[int], *, allow_absent: bool = True) -> Optional[list[float]]:
    if value is None:
        return None if allow_absent else []
    if not isinstance(value, (list, tuple)):
        return None
    if len(value) == 0:
        return None if allow_absent else []
    if len(value) != 7:
        raise ExperimentError(
            "INVALID_TRAJECTORY_VECTOR",
            f"Вектор точки должен содержать семь значений, получено {len(value)}",
        )
    ordered = []
    for index in indices:
        number = float(value[index])
        if not math.isfinite(number):
            raise ExperimentError("INVALID_TRAJECTORY", "В точке траектории нечисловое значение")
        ordered.append(number)
    return ordered


def trajectory_to_dict(
    trajectory: Any,
    *,
    version: str = "raw",
    source: Optional[str] = None,
) -> dict:
    """Сохраняет траекторию с исходными полями ROS и каноническим порядком осей."""
    names, points, raw = _trajectory_container(trajectory)
    indices = _ordered_indices(names)
    if not points:
        raise ExperimentError("INVALID_TRAJECTORY", "Траектория не содержит точек")
    ordered_names = list(JOINT_NAMES)
    normalized_points = []
    times_parts = []
    times_s = []
    has_velocities = False
    has_accelerations = False
    has_effort = False
    for index, point in enumerate(points):
        if not isinstance(point, dict):
            point = generic_message_to_dict(point)
        if "positions" not in point:
            raise ExperimentError(
                "INVALID_TRAJECTORY",
                f"Точка {index} не содержит positions",
            )
        positions = _vector(point.get("positions"), indices, allow_absent=False)
        velocities = _vector(point.get("velocities"), indices)
        accelerations = _vector(point.get("accelerations"), indices)
        effort = _vector(point.get("effort"), indices)
        has_velocities = has_velocities or velocities is not None
        has_accelerations = has_accelerations or accelerations is not None
        has_effort = has_effort or effort is not None
        time_parts = _duration_dict(point.get("time_from_start") or {})
        time_value = _seconds(time_parts)
        times_parts.append(time_parts)
        times_s.append(time_value)
        entry = {
            "index": index,
            "time_from_start": time_parts,
            "time_from_start_s": time_value,
            "positions": positions,
            "velocities": velocities,
            "accelerations": accelerations,
            "effort": effort,
            "ros_fields": copy.deepcopy(point),
        }
        normalized_points.append(entry)
    for index in range(1, len(times_s)):
        if not (times_s[index] > times_s[index - 1]):
            if abs(times_s[index] - times_s[index - 1]) <= 1e-12:
                # Одинаковые метки допустимы для сырого пути без времени.
                continue
            raise ExperimentError(
                "INVALID_TRAJECTORY_TIME",
                f"Временные метки траектории убывают в точке {index}",
            )
    steps = [times_s[i] - times_s[i - 1] for i in range(1, len(times_s))]
    positive_steps = [value for value in steps if value > 1e-12]
    nominal_step = None
    if positive_steps:
        # Номинальный шаг — наиболее частый с округлением до наносекунд.
        counts: dict[float, int] = {}
        for value in positive_steps:
            key = round(value, 9)
            counts[key] = counts.get(key, 0) + 1
        nominal_step = max(counts, key=lambda item: (counts[item], -abs(item - positive_steps[0])))
    last_step = steps[-1] if steps else None
    last_step_incomplete = bool(
        last_step is not None
        and positive_steps
        and last_step > 1e-12
        and nominal_step is not None
        and last_step < nominal_step - 1e-9
    )
    duration = (times_s[-1] - times_s[0]) if len(times_s) >= 2 else 0.0
    return {
        "schema_version": TRAJECTORY_SCHEMA,
        "version": str(version),
        "source": str(source or ("ros" if hasattr(trajectory, "joint_trajectory") else "dict")),
        "joint_names": ordered_names,
        "source_joint_order": names or list(JOINT_NAMES),
        "joint_order_reordered": bool(names and names != ordered_names),
        "point_count": len(normalized_points),
        "points": normalized_points,
        "times_s": times_s,
        "time_parts": times_parts,
        "time_range_s": [times_s[0], times_s[-1]],
        "duration_s": float(duration),
        "time_steps_s": steps,
        "nominal_step_s": nominal_step,
        "last_step_s": last_step,
        "last_partial_step_s": last_step if last_step_incomplete else None,
        "last_step_incomplete": last_step_incomplete,
        "has_velocities": bool(has_velocities),
        "has_accelerations": bool(has_accelerations),
        "has_effort": bool(has_effort),
        "ros_fields": copy.deepcopy(raw),
        "preserved_ros_fields": sorted(raw.keys()),
    }


def _number_text(value: Any) -> str:
    if value is None:
        return ""
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, int):
        return str(value)
    if isinstance(value, float):
        return repr(value)
    return str(value)


def trajectory_to_csv(trajectory: dict) -> str:
    """Экспортирует точки версии в CSV UTF-8 с обратимой точностью чисел."""
    record = trajectory_to_dict(trajectory) if not isinstance(trajectory, dict) or "points" not in trajectory else trajectory
    header = ["index", "time_sec", "time_nanosec", "time_from_start_s"]
    header.extend(f"joint{i}" for i in range(1, 8))
    header.extend(f"joint{i}_velocity" for i in range(1, 8))
    header.extend(f"joint{i}_acceleration" for i in range(1, 8))
    header.extend(f"joint{i}_effort" for i in range(1, 8))
    buffer = io.StringIO()
    writer = csv.writer(buffer, lineterminator="\n")
    writer.writerow(header)
    for point in record["points"]:
        row = [
            point["index"],
            point["time_from_start"]["sec"],
            point["time_from_start"]["nanosec"],
            _number_text(float(point["time_from_start_s"])),
        ]
        for key in ("positions", "velocities", "accelerations", "effort"):
            values = point.get(key)
            if values is None:
                row.extend([""] * 7)
            else:
                row.extend(_number_text(float(item)) for item in values)
        writer.writerow(row)
    return buffer.getvalue()


def validate_trajectory_record(record: dict) -> dict:
    """Повторно проверяет порядок осей, времена и полноту точек версии."""
    if not isinstance(record, dict) or not isinstance(record.get("points"), list):
        raise ExperimentError("INVALID_TRAJECTORY", "Запись траектории должна содержать точки")
    errors = []
    if record.get("joint_names") != list(JOINT_NAMES):
        errors.append("Порядок суставов не равен joint1…joint7")
    times = []
    for index, point in enumerate(record["points"]):
        for key in ("positions",):
            value = point.get(key)
            if not isinstance(value, list) or len(value) != 7:
                errors.append(f"Точка {index}: {key} должен содержать семь значений")
            elif any(not math.isfinite(float(v)) for v in value):
                errors.append(f"Точка {index}: {key} содержит нечисловое значение")
        times.append(float(point.get("time_from_start_s")))
    for index in range(1, len(times)):
        if times[index] < times[index - 1]:
            errors.append(f"Временные метки убывают в точке {index}")
    return {
        "valid": not errors,
        "errors": errors,
        "point_count": len(record["points"]),
        "order_axes": list(record.get("joint_names") or []),
        "ros_fields_preserved": bool(record.get("ros_fields")),
        "last_step_incomplete": bool(record.get("last_step_incomplete")),
    }


def prepare_raw_and_normalized(
    raw_trajectory: Any,
    normalize: Callable[[Any], Any],
    *,
    validate_normalized: Optional[Callable[[Any], Any]] = None,
) -> dict:
    """Сохраняет raw до TOTG и отдельно normalized; сбой TOTG не теряет raw."""
    raw_record = trajectory_to_dict(raw_trajectory, version="raw")
    result = {
        "raw": raw_record,
        "normalized": None,
        "normalization": {
            "status": "not_run",
            "method": "moveit_time_optimal (TOTG)",
            "reason": "",
            "raw_preserved": True,
        },
        "validation": {"status": "not_run", "valid": None, "errors": []},
    }
    try:
        normalized_message = normalize(raw_trajectory)
    except Exception as exc:
        result["normalization"]["status"] = "failed"
        result["normalization"]["reason"] = f"Ошибка параметризации TOTG: {exc}"
        return result
    if normalized_message is None:
        result["normalization"]["status"] = "failed"
        result["normalization"]["reason"] = "Параметризация TOTG не вернула траекторию"
        return result
    try:
        normalized_record = trajectory_to_dict(normalized_message, version="normalized")
    except Exception as exc:
        result["normalization"]["status"] = "failed"
        result["normalization"]["reason"] = f"Некорректная нормализованная траектория: {exc}"
        return result
    result["normalized"] = normalized_record
    result["normalization"]["status"] = "ok"
    if validate_normalized is not None:
        try:
            validation = validate_normalized(normalized_message)
            if isinstance(validation, dict):
                result["validation"] = validation
            else:
                result["validation"] = {"status": "ok", "valid": bool(validation), "errors": []}
        except Exception as exc:
            result["validation"] = {
                "status": "failed",
                "valid": False,
                "errors": [str(exc)],
            }
    else:
        result["validation"] = {
            "status": "not_run",
            "valid": None,
            "errors": [],
            "reason": "внешний валидатор не передан",
        }
    return result


__all__ = [
    "JOINT_NAMES",
    "TRAJECTORY_SCHEMA",
    "generic_message_to_dict",
    "trajectory_to_dict",
    "trajectory_to_csv",
    "validate_trajectory_record",
    "prepare_raw_and_normalized",
]
