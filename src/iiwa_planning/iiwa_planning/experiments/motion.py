"""Версионированный расчёт кинематических и пространственных метрик версии.

Модуль принимает неизменяемые точки одной версии траектории и явные
настройки, не зависит от ROS и не изменяет исходные данные. Время
нормализуется из ``time_from_start_s`` и ROS ``time_from_start``
(секунды и наносекунды), кватернионы приводятся к единичной норме в
порядке ``xyzw``. Временные оценки независимы от геометрических:
повреждение временной сетки отключает только зависящие от времени каналы,
а пропуски в каналах не склеиваются через соседние точки.

Условия применимости:

* точки должны быть упорядочены по времени, метки времени конечны и
  строго возрастают; отсутствие, повтор или убывание метки отключает
  временные производные с указанием индекса точки;
* если в точке одновременно заданы ``time_from_start_s`` и
  ``time_from_start``, их расхождение свыше 1 нс считается конфликтом;
* угловое ускорение требует не менее трёх точек с ненулевыми
  кватернионами и относительным углом меньше π − 10⁻⁹ рад;
* линейный рывок требует не менее четырёх точек с полным каналом
  положения TCP;
* отклонение локтя и максимум зазора вычисляются по исходным точкам
  версии без добавленных для объёма поз.
"""

from __future__ import annotations

import copy
import math
import time
from typing import Any, Iterable, Optional

import numpy as np

from .contracts import ExperimentError, sha256_value

MOTION_VERSION = "2"
TIME_CONFLICT_TOLERANCE_S = 1e-9
ROTATION_AMBIGUITY_RAD = 1e-9

MOTION_METRIC_KEYS = (
    "elbow_max_deviation_m",
    "max_clearance_m",
    "swept_volume_m3",
    "tcp_angular_acceleration_peak_rad_s2",
    "tcp_angular_acceleration_mean_rad_s2",
    "tcp_angular_acceleration_rms_rad_s2",
    "tcp_linear_jerk_peak_m_s3",
    "tcp_linear_jerk_mean_m_s3",
    "tcp_linear_jerk_rms_m_s3",
    "tcp_linear_jerk_squared_integral_m2_s5",
)

MOTION_METRIC_UNITS = {
    "elbow_max_deviation_m": "м",
    "max_clearance_m": "м",
    "swept_volume_m3": "м³",
    "tcp_angular_acceleration_peak_rad_s2": "рад/с²",
    "tcp_angular_acceleration_mean_rad_s2": "рад/с²",
    "tcp_angular_acceleration_rms_rad_s2": "рад/с²",
    "tcp_linear_jerk_peak_m_s3": "м/с³",
    "tcp_linear_jerk_mean_m_s3": "м/с³",
    "tcp_linear_jerk_rms_m_s3": "м/с³",
    "tcp_linear_jerk_squared_integral_m2_s5": "м²/с⁵",
}

MOTION_METHODS = {
    "elbow_max_deviation_m": (
        "максимум дискретного расстояния центра joint4 до замкнутого отрезка "
        "между первым и последним положениями той же версии"
    ),
    "max_clearance_m": (
        "максимум действительных расстояний environment.maximum_m; служебные "
        "значения и пропуски исключены, самоколлизии учитываются отдельно"
    ),
    "swept_volume_m3": (
        "объединение занятых ячеек сетки по центрам внутри замкнутых тел "
        "подвижных звеньев и инструмента с линейной интерполяцией суставов"
    ),
    "tcp_angular_acceleration_peak_rad_s2": (
        "пик нормы векторного углового ускорения TCP в неподвижных осях"
    ),
    "tcp_angular_acceleration_mean_rad_s2": (
        "взвешенное по времени среднее нормы углового ускорения TCP"
    ),
    "tcp_angular_acceleration_rms_rad_s2": (
        "взвешенный по времени RMS нормы углового ускорения TCP"
    ),
    "tcp_linear_jerk_peak_m_s3": "пик нормы линейного рывка TCP",
    "tcp_linear_jerk_mean_m_s3": (
        "взвешенное по времени среднее нормы линейного рывка TCP"
    ),
    "tcp_linear_jerk_rms_m_s3": (
        "взвешенный по времени RMS нормы линейного рывка TCP"
    ),
    "tcp_linear_jerk_squared_integral_m2_s5": (
        "взвешенный интеграл квадрата нормы линейного рывка TCP"
    ),
}

DEFAULT_SWEPT_VOLUME_SETTINGS = {
    "enabled": False,
    "voxel_size_m": 0.01,
    "origin_m": [0.0, 0.0, 0.0],
    "max_joint_step_rad": 0.01,
}

DEFAULT_VOLUME_LIMITS = {
    "max_poses": 50000,
    "max_cells": 2000000,
    "max_checks": 50000000,
    "max_time_s": 90.0,
}


def _finite(value: Any) -> Optional[float]:
    if isinstance(value, bool) or value is None:
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def _safe_json(value: Any) -> Any:
    if isinstance(value, dict):
        return {str(key): _safe_json(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_safe_json(item) for item in value]
    if isinstance(value, (np.integer,)):
        return int(value)
    if isinstance(value, (np.floating,)):
        value = float(value)
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    return value


def _time_candidate(value: Any) -> tuple[Optional[float], str]:
    """Разбирает одно представление времени в секунды."""
    if isinstance(value, dict):
        if "sec" in value or "nanosec" in value or "nsec" in value:
            sec = _finite(value.get("sec", 0))
            nanosec = _finite(value.get("nanosec", value.get("nsec", 0)))
            if sec is None or nanosec is None:
                return None, "временная метка содержит нечисловые секунды или наносекунды"
            return sec + nanosec * 1e-9, ""
        if "seconds" in value or "nanoseconds" in value:
            sec = _finite(value.get("seconds", 0))
            nanosec = _finite(value.get("nanoseconds", 0))
            if sec is None or nanosec is None:
                return None, "временная метка содержит нечисловые секунды или наносекунды"
            return sec + nanosec * 1e-9, ""
        return None, "временная метка имеет неизвестный формат"
    if hasattr(value, "sec"):
        sec = _finite(getattr(value, "sec", 0))
        nanosec = _finite(getattr(value, "nanosec", getattr(value, "nsec", 0)))
        if sec is None or nanosec is None:
            return None, "временная метка содержит нечисловые секунды или наносекунды"
        return sec + nanosec * 1e-9, ""
    number = _finite(value)
    if number is None:
        return None, "временная метка не является конечным числом"
    return number, ""


def resolve_point_time(point: Any, index: int = 0) -> tuple[Optional[float], str, str]:
    """Возвращает время точки в секундах, русскую причину и код ошибки.

    Принимает ``time_from_start_s`` и ROS ``time_from_start``; конфликт
    двух форм свыше 1 нс считается ошибкой времени.
    """
    forms: list[tuple[str, Any]] = []
    if isinstance(point, dict):
        if point.get("time_from_start_s") is not None:
            forms.append(("time_from_start_s", point.get("time_from_start_s")))
        if point.get("time_from_start") is not None:
            forms.append(("time_from_start", point.get("time_from_start")))
        for key in ("time_s", "time", "t"):
            if point.get(key) is not None:
                forms.append((key, point.get(key)))
        stamp = point.get("stamp")
        if isinstance(stamp, dict) and ("sec" in stamp or "nanosec" in stamp):
            forms.append(("stamp", stamp))
    else:
        for attr in ("time_from_start_s", "time_from_start", "time_s", "time", "t"):
            value = getattr(point, attr, None)
            if value is not None:
                forms.append((attr, value))
        stamp = getattr(point, "stamp", None)
        if stamp is not None:
            forms.append(("stamp", stamp))
    if not forms:
        return None, f"временная метка отсутствует в точке {index}", "time_missing"
    parsed: list[tuple[str, float]] = []
    for name, raw in forms:
        value, reason = _time_candidate(raw)
        if value is None:
            return None, f"{reason} в точке {index}", "time_invalid"
        parsed.append((name, value))
    reference_name, reference_value = parsed[0]
    for name, value in parsed[1:]:
        if abs(value - reference_value) > TIME_CONFLICT_TOLERANCE_S:
            return (
                None,
                (
                    f"конфликт временных меток в точке {index}: {reference_name}="
                    f"{reference_value!r} с и {name}={value!r} с расходятся больше 1 нс"
                ),
                "time_conflict",
            )
    return reference_value, "", ""


def normalize_time_grid(points: Any) -> dict:
    """Нормализует и проверяет временную сетку версии без подстановки индекса."""
    items = list(points or [])
    times: list[float] = []
    for index, point in enumerate(items):
        value, reason, code = resolve_point_time(point, index)
        if value is None:
            return {
                "available": False,
                "times": [],
                "reason": reason,
                "reason_code": code,
                "index": index,
                "point_count": len(items),
                "method": (
                    "нормализация time_from_start_s и ROS time_from_start "
                    "(sec + nanosec·1e-9) в секунды; проверка конечности и строгого возрастания"
                ),
            }
        times.append(value)
    for index in range(1, len(times)):
        if times[index] == times[index - 1]:
            return {
                "available": False,
                "times": [],
                "reason": (
                    f"временные метки повторяются в точке {index}: "
                    f"t={times[index]!r} с"
                ),
                "reason_code": "time_repeated",
                "index": index,
                "point_count": len(items),
                "method": (
                    "нормализация time_from_start_s и ROS time_from_start "
                    "(sec + nanosec·1e-9) в секунды; проверка конечности и строгого возрастания"
                ),
            }
        if times[index] < times[index - 1]:
            return {
                "available": False,
                "times": [],
                "reason": (
                    f"временные метки убывают в точке {index}: "
                    f"{times[index]!r} с меньше {times[index - 1]!r} с"
                ),
                "reason_code": "time_decreasing",
                "index": index,
                "point_count": len(items),
                "method": (
                    "нормализация time_from_start_s и ROS time_from_start "
                    "(sec + nanosec·1e-9) в секунды; проверка конечности и строгого возрастания"
                ),
            }
    return {
        "available": True,
        "times": times,
        "reason": "",
        "reason_code": "",
        "index": None,
        "point_count": len(items),
        "duration_s": (times[-1] - times[0]) if len(times) >= 2 else 0.0,
        "method": (
            "нормализация time_from_start_s и ROS time_from_start "
            "(sec + nanosec·1e-9) в секунды; проверка конечности и строгого возрастания"
        ),
    }


def _normalize_times_sequence(times: Any) -> dict:
    if times is None:
        return {
            "available": False,
            "times": [],
            "reason": "временные метки не переданы",
            "reason_code": "time_missing",
            "index": 0,
        }
    items = [{"time_from_start_s": value} for value in list(times)]
    return normalize_time_grid(items)


def _point_index(point: Any, position: int) -> int:
    if isinstance(point, dict):
        value = point.get("index")
        if isinstance(value, int) and not isinstance(value, bool) and value >= 0:
            return value
        if isinstance(value, float) and value.is_integer() and value >= 0:
            return int(value)
    return int(position)


def _raw_point_field(point: Any, keys: Iterable[str]) -> tuple[bool, Any]:
    for key in keys:
        if isinstance(point, dict):
            if key in point:
                return True, point[key]
        elif hasattr(point, key):
            value = getattr(point, key)
            if value is not None:
                return True, value
    return False, None


def _parse_vector3(value: Any) -> Optional[list[float]]:
    if value is None:
        return None
    if isinstance(value, dict):
        if "position" in value and isinstance(value["position"], dict):
            value = value["position"]
        if not all(key in value for key in ("x", "y", "z")):
            return None
        raw = [value.get("x"), value.get("y"), value.get("z")]
    elif isinstance(value, (list, tuple, np.ndarray)):
        if len(value) < 3:
            return None
        raw = list(value)[:3]
    elif all(hasattr(value, key) for key in ("x", "y", "z")):
        raw = [getattr(value, "x"), getattr(value, "y"), getattr(value, "z")]
    else:
        return None
    numbers = [_finite(item) for item in raw]
    if any(item is None for item in numbers):
        return None
    return [float(item) for item in numbers]


def extract_position_channel(
    points: Any,
    keys: Iterable[str] = ("tcp_position", "tcp", "tcp_position_m", "position"),
    *,
    label: str = "положения TCP",
    reason_code: str = "tcp_positions_unavailable",
) -> tuple[Optional[list[np.ndarray]], dict]:
    """Извлекает полный канал трёхмерных положений; пропуски не склеиваются."""
    items = list(points or [])
    if not items:
        return None, {
            "available": False,
            "reason": f"{label}: ряд пуст",
            "reason_code": reason_code,
            "index": 0,
        }
    values: list[np.ndarray] = []
    any_present = False
    for position, point in enumerate(items):
        present, raw = _raw_point_field(point, keys)
        if not present:
            return None, {
                "available": False,
                "reason": (
                    f"{label}: канал отсутствует в точке {position}; пропуски не соединяются"
                ),
                "reason_code": "channel_missing" if position == 0 else "channel_gap",
                "index": position,
            }
        any_present = any_present or raw is not None
        vector = _parse_vector3(raw)
        if vector is None:
            return None, {
                "available": False,
                "reason": (
                    f"{label}: канал неполон или содержит нечисловое значение "
                    f"в точке {position}; пропуски не соединяются"
                ),
                "reason_code": "channel_gap",
                "index": position,
            }
        values.append(np.asarray(vector, dtype=float))
    if not any_present:
        return None, {
            "available": False,
            "reason": f"{label}: данные отсутствуют",
            "reason_code": reason_code,
            "index": None,
        }
    return values, {"available": True, "reason": "", "reason_code": "", "index": None}


def _parse_quaternion_raw(value: Any, order: str = "xyzw") -> tuple[Optional[np.ndarray], str]:
    """Разбирает кватернион и возвращает xyzw; нулевая норма — отдельная причина."""
    if value is None:
        return None, "кватернион отсутствует"
    if isinstance(value, dict) and "orientation" in value:
        value = value["orientation"]
    raw = None
    if isinstance(value, dict):
        if all(key in value for key in ("x", "y", "z", "w")):
            raw = [value["x"], value["y"], value["z"], value["w"]]
        elif all(key in value for key in ("qx", "qy", "qz", "qw")):
            raw = [value["qx"], value["qy"], value["qz"], value["qw"]]
    elif isinstance(value, (list, tuple, np.ndarray)) and len(value) == 4:
        raw = list(value)
        if str(order).lower() == "wxyz":
            raw = [raw[1], raw[2], raw[3], raw[0]]
    elif all(hasattr(value, key) for key in ("x", "y", "z", "w")):
        raw = [getattr(value, "x"), getattr(value, "y"), getattr(value, "z"), getattr(value, "w")]
    if raw is None:
        return None, "кватернион должен содержать четыре координаты"
    numbers = [_finite(item) for item in raw]
    if any(item is None for item in numbers):
        return None, "кватернион содержит нечисловое значение"
    q = np.asarray([float(item) for item in numbers], dtype=float)
    norm = float(np.linalg.norm(q))
    if norm <= 1e-15:
        return None, "нулевой кватернион"
    return q / norm, ""


def extract_quaternion_channel(
    points: Any,
    keys: Iterable[str] = ("tcp_orientation", "orientation", "quaternion", "quat"),
    *,
    order: str = "xyzw",
) -> tuple[Optional[list[np.ndarray]], dict]:
    """Извлекает полный канал ориентаций, приводя ненулевые кватернионы к xyzw."""
    items = list(points or [])
    if not items:
        return None, {
            "available": False,
            "reason": "ориентации TCP: ряд пуст",
            "reason_code": "orientations_unavailable",
            "index": 0,
        }
    values: list[np.ndarray] = []
    any_present = False
    for position, point in enumerate(items):
        present, raw = _raw_point_field(point, keys)
        if not present or raw is None:
            return None, {
                "available": False,
                "reason": (
                    f"ориентации TCP: канал отсутствует в точке {position}; пропуски не соединяются"
                ),
                "reason_code": "channel_missing" if position == 0 else "channel_gap",
                "index": position,
            }
        any_present = True
        quat, reason = _parse_quaternion_raw(raw, order)
        if quat is None:
            code = "ambiguous_rotation" if "нулевой" in reason else "invalid_orientation"
            return None, {
                "available": False,
                "reason": f"ориентации TCP: {reason} в точке {position}",
                "reason_code": code,
                "index": position,
            }
        values.append(quat)
    if not any_present:
        return None, {
            "available": False,
            "reason": "ориентации TCP отсутствуют",
            "reason_code": "orientations_unavailable",
            "index": None,
        }
    return values, {"available": True, "reason": "", "reason_code": "", "index": None}


def extract_joint_positions_channel(points: Any) -> tuple[Optional[list[list[float]]], dict]:
    items = list(points or [])
    if not items:
        return None, {"available": False, "reason": "положения суставов отсутствуют: ряд пуст", "reason_code": "joints_unavailable", "index": 0}
    values: list[list[float]] = []
    for position, point in enumerate(items):
        if isinstance(point, dict):
            raw = point.get("positions", point.get("position"))
        else:
            raw = getattr(point, "positions", None)
        if raw is None:
            return None, {
                "available": False,
                "reason": f"положения суставов отсутствуют в точке {position}",
                "reason_code": "channel_missing" if position == 0 else "channel_gap",
                "index": position,
            }
        try:
            row = [float(item) for item in raw]
        except Exception:
            return None, {
                "available": False,
                "reason": f"положения суставов некорректны в точке {position}",
                "reason_code": "channel_gap",
                "index": position,
            }
        if len(row) != 7 or any(not math.isfinite(item) for item in row):
            return None, {
                "available": False,
                "reason": f"положения суставов должны содержать семь конечных чисел в точке {position}",
                "reason_code": "channel_gap",
                "index": position,
            }
        values.append(row)
    return values, {"available": True, "reason": "", "reason_code": "", "index": None}


# ---------------------------------------------------------------------------
# Кватернионы и производные TCP
# ---------------------------------------------------------------------------


def _quat_mul(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    x1, y1, z1, w1 = (float(v) for v in a)
    x2, y2, z2, w2 = (float(v) for v in b)
    return np.asarray(
        [
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        ],
        dtype=float,
    )


def _quat_conj(q: np.ndarray) -> np.ndarray:
    return np.asarray([-q[0], -q[1], -q[2], q[3]], dtype=float)


def rotation_vector_between(
    q0: Any,
    q1: Any,
    *,
    angle_tolerance: float = ROTATION_AMBIGUITY_RAD,
) -> tuple[Optional[np.ndarray], str]:
    """Вектор логарифма относительного поворота R1·R0ᵀ в неподвижных осях."""
    a, reason_a = _parse_quaternion_raw(q0)
    b, reason_b = _parse_quaternion_raw(q1)
    if a is None or b is None:
        return None, reason_a or reason_b
    q_rel = _quat_mul(b, _quat_conj(a))
    norm = float(np.linalg.norm(q_rel))
    if norm <= 1e-15:
        return None, "нулевой относительный кватернион"
    q_rel = q_rel / norm
    if q_rel[3] < 0.0:
        q_rel = -q_rel
    vector = q_rel[:3]
    vector_norm = float(np.linalg.norm(vector))
    scalar = max(0.0, min(1.0, float(q_rel[3])))
    angle = 2.0 * math.atan2(vector_norm, scalar)
    if abs(angle - math.pi) <= float(angle_tolerance):
        return None, "относительный угол равен π: ось вращения неоднозначна"
    if vector_norm <= 1e-15 or angle <= 1e-15:
        return np.zeros(3, dtype=float), ""
    return (vector / vector_norm) * angle, ""


def _weighted_norm_summary(samples: list[dict], *, duration_s: Optional[float], kind: str, metric_prefix: str) -> dict:
    norms = [float(sample["norm"]) for sample in samples]
    weights = [float(sample["weight_s"]) for sample in samples]
    if not norms:
        return {
            "available": False,
            "reason": "",
            "peak": None,
            "mean": None,
            "rms": None,
            "integral_square": None,
            "weight_sum_s": 0.0,
            "coverage_fraction": None,
            "sample_count": 0,
        }
    peak = max(norms)
    peak_index = norms.index(peak)
    total_weight = float(sum(weights))
    mean = sum(w * s for w, s in zip(weights, norms)) / total_weight if total_weight > 0 else None
    rms = (
        math.sqrt(sum(w * s * s for w, s in zip(weights, norms)) / total_weight)
        if total_weight > 0 else None
    )
    integral_square = float(sum(w * s * s for w, s in zip(weights, norms)))
    coverage = None
    if duration_s is not None and duration_s > 0.0:
        coverage = min(1.0, total_weight / duration_s)
    return {
        "available": True,
        "reason": "",
        "kind": kind,
        "metric_prefix": metric_prefix,
        "peak": float(peak),
        "mean": float(mean) if mean is not None else None,
        "rms": float(rms) if rms is not None else None,
        "integral_square": integral_square,
        "weight_sum_s": total_weight,
        "sum_weights_s": total_weight,
        "coverage_fraction": coverage,
        "duration_s": duration_s,
        "sample_count": len(samples),
        "peak_index": int(samples[peak_index]["start_index"]),
        "peak_time_s": float(samples[peak_index]["time_s"]),
        "peak_window": {
            "start_index": int(samples[peak_index]["start_index"]),
            "end_index": int(samples[peak_index]["end_index"]),
        },
        "weights_rule": (
            "w[i]=(t[i+k]-t[i])/k; peak=max(s), mean=Σws/Σw, rms=√(Σws²/Σw)"
        ),
    }


def weighted_derivative_summary(
    samples: list[dict],
    *,
    duration_s: Optional[float] = None,
    kind: str = "",
    metric_prefix: str = "",
) -> dict:
    """Взвешенная сводка производной по окнам с весами и покрытием."""
    return _weighted_norm_summary(
        samples,
        duration_s=duration_s,
        kind=kind,
        metric_prefix=metric_prefix,
    )


def _angular_acceleration_from_channels(
    quaternions: list[np.ndarray],
    times: list[float],
    indices: list[int],
    *,
    frame_id: str,
    time_reason: str = "",
    time_code: str = "",
) -> dict:
    base = {
        "available": False,
        "reason": "",
        "reason_code": "",
        "unit": "рад/с²",
        "frame_id": str(frame_id),
        "method": (
            "логарифм относительного поворота log(R[i+1]·R[i]ᵀ) на интервале; "
            "угловая скорость в середине интервала; α=(ω[i+1]−ω[i])/(m[i+1]−m[i])"
        ),
        "parameters": {
            "order": 2,
            "window_points": 3,
            "weight": "w[i]=(t[i+2]−t[i])/2",
            "time_rule": "среднее времён окна",
            "frame": "неподвижные оси кадра анализа",
            "quaternion_normalization": "xyzw, единичная норма, смена знака не влияет",
            "ambiguity_tolerance_rad": ROTATION_AMBIGUITY_RAD,
        },
        "samples": [],
        "peak": None,
        "mean": None,
        "rms": None,
        "weight_sum_s": 0.0,
        "coverage_fraction": None,
        "sample_count": 0,
    }
    if time_reason:
        return {**base, "reason": time_reason, "reason_code": time_code or "time_error"}
    if len(quaternions) < 3:
        return {
            **base,
            "reason": (
                f"недостаточно точек для углового ускорения TCP: требуется не менее трёх, "
                f"получено {len(quaternions)}"
            ),
            "reason_code": "insufficient_points",
        }
    omega: list[np.ndarray] = []
    mid_times: list[float] = []
    for index in range(len(quaternions) - 1):
        rotvec, reason = rotation_vector_between(quaternions[index], quaternions[index + 1])
        if rotvec is None:
            problem = (
                f"смежные точки {indices[index]} и {indices[index + 1]}"
                if "π" in reason
                else f"точка {indices[index]}"
            )
            return {
                **base,
                "reason": f"угловое ускорение недоступно: {reason} ({problem})",
                "reason_code": "ambiguous_rotation",
                "problem_pair": [indices[index], indices[index + 1]],
                "problem_index": indices[index + 1] if "π" in reason else indices[index],
            }
        dt = times[index + 1] - times[index]
        if dt <= 0.0:
            return {
                **base,
                "reason": f"угловое ускорение недоступно: интервал времени между точками {indices[index]} и {indices[index + 1]} не положителен",
                "reason_code": "time_error",
            }
        omega.append(rotvec / dt)
        mid_times.append(0.5 * (times[index] + times[index + 1]))
    samples: list[dict] = []
    for index in range(len(omega) - 1):
        delta_mid = mid_times[index + 1] - mid_times[index]
        if delta_mid <= 0.0:
            return {
                **base,
                "reason": f"угловое ускорение недоступно: середины интервалов не возрастают около точки {indices[index + 1]}",
                "reason_code": "time_error",
            }
        alpha = (omega[index + 1] - omega[index]) / delta_mid
        sample_time = 0.5 * (mid_times[index] + mid_times[index + 1])
        weight = (times[index + 2] - times[index]) / 2.0
        norm = float(np.linalg.norm(alpha))
        samples.append(
            {
                "kind": "angular_acceleration",
                "start_index": int(indices[index]),
                "end_index": int(indices[index + 2]),
                "time_s": float(sample_time),
                "weight_s": float(weight),
                "vector": [float(v) for v in alpha],
                "x": float(alpha[0]),
                "y": float(alpha[1]),
                "z": float(alpha[2]),
                "norm": norm,
                "unit": "рад/с²",
                "frame_id": str(frame_id),
                "method": "log(R[i+1]R[i]ᵀ); центральная разность ω на серединах интервалов",
            }
        )
    summary = _weighted_norm_summary(
        samples,
        duration_s=(times[-1] - times[0]) if len(times) >= 2 else None,
        kind="angular_acceleration",
        metric_prefix="tcp_angular_acceleration",
    )
    return {
        **base,
        **summary,
        "available": True,
        "reason": "",
        "reason_code": "",
        "samples": samples,
        "values": [[float(v) for v in sample["vector"]] for sample in samples],
    }


def angular_acceleration_metrics(
    points: Any = None,
    *,
    orientations: Any = None,
    times: Any = None,
    frame_id: str = "world",
    quaternion_order: str = "xyzw",
    time_result: Optional[dict] = None,
) -> dict:
    """Векторное угловое ускорение TCP в неподвижных осях по точкам версии."""
    items = list(points or []) if points is not None else []
    if orientations is not None:
        q_items = list(orientations)
        quats: list[np.ndarray] = []
        any_present = False
        for index, raw in enumerate(q_items):
            if raw is None:
                return _angular_acceleration_from_channels(
                    [], [], [], frame_id=frame_id,
                    time_reason=f"ориентации TCP: канал отсутствует в точке {index}",
                    time_code="channel_gap",
                )
            any_present = True
            quat, reason = _parse_quaternion_raw(raw, quaternion_order)
            if quat is None:
                return _angular_acceleration_from_channels(
                    [], [], [], frame_id=frame_id,
                    time_reason=f"ориентации TCP: {reason} в точке {index}",
                    time_code="ambiguous_rotation" if "нулевой" in reason else "invalid_orientation",
                )
            quats.append(quat)
        if not any_present:
            return _angular_acceleration_from_channels(
                [], [], [], frame_id=frame_id,
                time_reason="ориентации TCP отсутствуют",
                time_code="orientations_unavailable",
            )
        indices = [_point_index(q_items[index], index) for index in range(len(q_items))]
        grid = time_result or _normalize_times_sequence(times if times is not None else [
            (getattr(item, "time_from_start_s", None) if not isinstance(item, dict) else None)
            for item in q_items
        ])
    else:
        grid = time_result or normalize_time_grid(items)
        quats, meta = extract_quaternion_channel(items, order=quaternion_order)
        indices = [_point_index(point, position) for position, point in enumerate(items)]
        if not grid.get("available"):
            return _angular_acceleration_from_channels(
                [], [], [], frame_id=frame_id,
                time_reason=str(grid.get("reason") or "временная сетка недоступна"),
                time_code=str(grid.get("reason_code") or "time_error"),
            )
        if quats is None:
            return _angular_acceleration_from_channels(
                [], [], [], frame_id=frame_id,
                time_reason=str(meta.get("reason") or "ориентации недоступны"),
                time_code=str(meta.get("reason_code") or "orientations_unavailable"),
            )
    if not grid.get("available"):
        return _angular_acceleration_from_channels(
            [], [], [], frame_id=frame_id,
            time_reason=str(grid.get("reason") or "временная сетка недоступна"),
            time_code=str(grid.get("reason_code") or "time_error"),
        )
    grid_times = [float(value) for value in grid.get("times") or []]
    if len(grid_times) != len(quats):
        return _angular_acceleration_from_channels(
            [], [], [], frame_id=frame_id,
            time_reason="число временных меток не совпадает с числом ориентаций",
            time_code="time_mismatch",
        )
    return _angular_acceleration_from_channels(
        quats, grid_times, indices, frame_id=frame_id
    )


def _linear_jerk_from_channels(
    positions: list[np.ndarray],
    times: list[float],
    indices: list[int],
    *,
    frame_id: str,
    time_reason: str = "",
    time_code: str = "",
) -> dict:
    base = {
        "available": False,
        "reason": "",
        "reason_code": "",
        "unit": "м/с³",
        "frame_id": str(frame_id),
        "method": (
            "разделённые разности D₀=p, Dₖ[i]=(Dₖ₋₁[i+1]−Dₖ₋₁[i])/(t[i+k]−t[i]), "
            "j[i]=6·D₃[i]; время — среднее четырёх времён окна"
        ),
        "parameters": {
            "order": 3,
            "window_points": 4,
            "weight": "w[i]=(t[i+3]−t[i])/3",
            "time_rule": "среднее времён окна",
            "frame": "неподвижные оси кадра анализа",
            "edge_policy": "без дополнения краёв искусственными отсчётами",
            "smoothing": "без сглаживания по умолчанию",
        },
        "samples": [],
        "peak": None,
        "mean": None,
        "rms": None,
        "integral_square": None,
        "weight_sum_s": 0.0,
        "coverage_fraction": None,
        "sample_count": 0,
    }
    if time_reason:
        return {**base, "reason": time_reason, "reason_code": time_code or "time_error"}
    if len(positions) < 4:
        return {
            **base,
            "reason": (
                f"требуется не менее четырёх точек для линейного рывка TCP, "
                f"получено {len(positions)}"
            ),
            "reason_code": "insufficient_points",
        }
    d1: list[np.ndarray] = []
    d2: list[np.ndarray] = []
    d3: list[np.ndarray] = []
    for index in range(len(positions) - 1):
        dt = times[index + 1] - times[index]
        if dt <= 0.0:
            return {
                **base,
                "reason": f"линейный рывок недоступен: интервал времени между точками {indices[index]} и {indices[index + 1]} не положителен",
                "reason_code": "time_error",
            }
        d1.append((positions[index + 1] - positions[index]) / dt)
    for index in range(len(d1) - 1):
        denominator = times[index + 2] - times[index]
        if denominator <= 0.0:
            return {
                **base,
                "reason": f"линейный рывок недоступен: шаг разделённой разности около точки {indices[index]} не положителен",
                "reason_code": "time_error",
            }
        d2.append((d1[index + 1] - d1[index]) / denominator)
    for index in range(len(d2) - 1):
        denominator = times[index + 3] - times[index]
        if denominator <= 0.0:
            return {
                **base,
                "reason": f"линейный рывок недоступен: шаг разделённой разности около точки {indices[index]} не положителен",
                "reason_code": "time_error",
            }
        d3.append((d2[index + 1] - d2[index]) / denominator)
    samples: list[dict] = []
    for index, derivative in enumerate(d3):
        jerk = 6.0 * derivative
        sample_time = sum(times[index:index + 4]) / 4.0
        weight = (times[index + 3] - times[index]) / 3.0
        norm = float(np.linalg.norm(jerk))
        samples.append(
            {
                "kind": "linear_jerk",
                "start_index": int(indices[index]),
                "end_index": int(indices[index + 3]),
                "time_s": float(sample_time),
                "weight_s": float(weight),
                "vector": [float(v) for v in jerk],
                "x": float(jerk[0]),
                "y": float(jerk[1]),
                "z": float(jerk[2]),
                "norm": norm,
                "unit": "м/с³",
                "frame_id": str(frame_id),
                "method": "разделённые разности четвёртого порядка по фактическим временам",
            }
        )
    summary = _weighted_norm_summary(
        samples,
        duration_s=(times[-1] - times[0]) if len(times) >= 2 else None,
        kind="linear_jerk",
        metric_prefix="tcp_linear_jerk",
    )
    return {
        **base,
        **summary,
        "available": True,
        "reason": "",
        "reason_code": "",
        "samples": samples,
        "values": [[float(v) for v in sample["vector"]] for sample in samples],
    }


def linear_jerk_metrics(
    points: Any = None,
    *,
    positions: Any = None,
    times: Any = None,
    frame_id: str = "world",
    time_result: Optional[dict] = None,
) -> dict:
    """Линейный рывок TCP по четырём последовательным позициям и реальным временам."""
    items = list(points or []) if points is not None else []
    if positions is not None:
        pos_items = list(positions)
        parsed: list[np.ndarray] = []
        for index, raw in enumerate(pos_items):
            vector = _parse_vector3(raw)
            if vector is None:
                return _linear_jerk_from_channels(
                    [], [], [], frame_id=frame_id,
                    time_reason=(
                        f"положения TCP: канал неполон или содержит нечисловое значение "
                        f"в точке {index}; пропуски не соединяются"
                    ),
                    time_code="channel_gap",
                )
            parsed.append(np.asarray(vector, dtype=float))
        indices = [_point_index(pos_items[index], index) for index in range(len(pos_items))]
        grid = time_result or _normalize_times_sequence(times)
    else:
        grid = time_result or normalize_time_grid(items)
        parsed, meta = extract_position_channel(items)
        indices = [_point_index(point, position) for position, point in enumerate(items)]
        if not grid.get("available"):
            return _linear_jerk_from_channels(
                [], [], [], frame_id=frame_id,
                time_reason=str(grid.get("reason") or "временная сетка недоступна"),
                time_code=str(grid.get("reason_code") or "time_error"),
            )
        if parsed is None:
            return _linear_jerk_from_channels(
                [], [], [], frame_id=frame_id,
                time_reason=str(meta.get("reason") or "положения TCP недоступны"),
                time_code=str(meta.get("reason_code") or "tcp_positions_unavailable"),
            )
    if not grid.get("available"):
        return _linear_jerk_from_channels(
            [], [], [], frame_id=frame_id,
            time_reason=str(grid.get("reason") or "временная сетка недоступна"),
            time_code=str(grid.get("reason_code") or "time_error"),
        )
    grid_times = [float(value) for value in grid.get("times") or []]
    if len(grid_times) != len(parsed):
        return _linear_jerk_from_channels(
            [], [], [], frame_id=frame_id,
            time_reason="число временных меток не совпадает с числом позиций TCP",
            time_code="time_mismatch",
        )
    return _linear_jerk_from_channels(
        parsed, grid_times, indices, frame_id=frame_id
    )


# ---------------------------------------------------------------------------
# Геометрические оценки
# ---------------------------------------------------------------------------


def elbow_deviation_metrics(
    points: Any = None,
    *,
    positions: Any = None,
    times: Any = None,
    frame_id: str = "world",
    reference_joint: str = "joint4",
    time_result: Optional[dict] = None,
) -> dict:
    """Максимальное отклонение центра joint4 от отрезка между крайними точками."""
    items = list(points or []) if points is not None else []
    base = {
        "available": False,
        "reason": "",
        "reason_code": "",
        "unit": "м",
        "value": None,
        "maximum_m": None,
        "frame_id": str(frame_id),
        "reference_joint": str(reference_joint),
        "method": (
            "дискретное расстояние ‖r−u·clamp((r·u)/(u·u),0,1)‖ до замкнутого "
            "отрезка между первым и последним положениями joint4; первая точка максимума"
        ),
        "discrete": True,
        "warning": "оценка дискретна по точкам версии; между точками не требуется",
    }
    if positions is not None:
        pos_items = list(positions)
        parsed: list[np.ndarray] = []
        for index, raw in enumerate(pos_items):
            vector = _parse_vector3(raw)
            if vector is None:
                return {
                    **base,
                    "reason": f"положение joint4: некорректные координаты в точке {index}",
                    "reason_code": "channel_gap",
                    "index": index,
                }
            parsed.append(np.asarray(vector, dtype=float))
        indices = [_point_index(pos_items[index], index) for index in range(len(pos_items))]
        grid = time_result or _normalize_times_sequence(times)
    else:
        parsed, meta = extract_position_channel(
            items,
            keys=("elbow_position_m", "joint4_position", "elbow_position", "elbow"),
            label="положение центра joint4",
            reason_code="missing_model",
        )
        indices = [_point_index(point, position) for position, point in enumerate(items)]
        if parsed is None:
            return {
                **base,
                "reason": (
                    "отклонение локтя недоступно: модель попытки не содержит "
                    f"подтверждённого положения joint4 ({meta.get('reason')})"
                ),
                "reason_code": "missing_model",
                "index": meta.get("index"),
            }
        grid = time_result or normalize_time_grid(items)
    if not parsed:
        return {**base, "reason": "отклонение локтя недоступно: точки отсутствуют", "reason_code": "insufficient_points"}
    grid_times = grid.get("times") if grid.get("available") else None
    if len(parsed) == 1:
        time_value = grid_times[0] if grid_times and len(grid_times) == 1 else None
        return {
            **base,
            "available": True,
            "reason": "",
            "reason_code": "",
            "value": 0.0,
            "maximum_m": 0.0,
            "index": int(indices[0]),
            "source_index": int(indices[0]),
            "time_s": time_value,
            "time_reason": "" if time_value is not None else "временная метка недоступна",
            "start_index": int(indices[0]),
            "end_index": int(indices[0]),
            "start_m": [float(v) for v in parsed[0]],
            "end_m": [float(v) for v in parsed[-1]],
            "elbow_at_max_m": [float(v) for v in parsed[0]],
            "point_count": 1,
            "sample_count": 1,
        }
    start = parsed[0]
    end = parsed[-1]
    direction = end - start
    u_squared = float(np.dot(direction, direction))
    distances: list[float] = []
    for point in parsed:
        r = point - start
        if u_squared <= 1e-12 ** 2:
            distance = float(np.linalg.norm(r))
        else:
            projection = float(np.dot(r, direction)) / u_squared
            projection = min(1.0, max(0.0, projection))
            distance = float(np.linalg.norm(r - projection * direction))
        distances.append(distance)
    maximum = max(distances)
    max_position = distances.index(maximum)
    time_value = None
    time_reason = ""
    if grid_times is not None and max_position < len(grid_times):
        time_value = float(grid_times[max_position])
    elif not grid.get("available"):
        time_reason = str(grid.get("reason") or "временная сетка недоступна")
    return {
        **base,
        "available": True,
        "reason": "",
        "reason_code": "",
        "value": float(maximum),
        "maximum_m": float(maximum),
        "index": int(indices[max_position]),
        "source_index": int(indices[max_position]),
        "time_s": time_value,
        "time_reason": time_reason,
        "start_index": int(indices[0]),
        "end_index": int(indices[-1]),
        "start_m": [float(v) for v in start],
        "end_m": [float(v) for v in end],
        "elbow_at_max_m": [float(v) for v in parsed[max_position]],
        "point_count": len(parsed),
        "sample_count": len(parsed),
        "distances_m": distances,
    }


def _valid_distance(value: Any) -> Optional[float]:
    number = _finite(value)
    if number is None:
        return None
    if number < 0.0 or number >= 1e9:
        return None
    return number


def max_clearance_metrics(
    points: Any = None,
    *,
    distances: Any = None,
    times: Any = None,
    clearance_result: Optional[dict] = None,
) -> dict:
    """Максимум environment.maximum_m с раздельным учётом пропусков и самоколлизий."""
    base = {
        "available": False,
        "reason": "",
        "reason_code": "",
        "unit": "м",
        "value": None,
        "maximum_m": None,
        "method": (
            "максимум действительных расстояний до ближайшего препятствия окружения "
            "(environment.maximum_m); служебные значения и пропуски исключены; "
            "самоколлизии учитываются отдельно"
        ),
        "self_collisions_ignored": True,
    }
    if clearance_result is not None:
        environment = (clearance_result or {}).get("environment") or {}
        if environment.get("available"):
            return {
                **base,
                "available": True,
                "reason": "",
                "value": float(environment.get("maximum_m")),
                "maximum_m": float(environment.get("maximum_m")),
                "maximum_index": environment.get("maximum_index"),
                "maximum_time_s": environment.get("maximum_time_s"),
                "used_count": int(environment.get("valid_count", 0)),
                "skipped_count": int(environment.get("missing_count", environment.get("sample_count", 0) - environment.get("valid_count", 0))),
                "missing_indices": list(environment.get("missing_indices") or []),
                "sample_count": int(environment.get("sample_count", 0)),
            }
        return {
            **base,
            "reason": str(
                environment.get("reason")
                or "максимум зазора недоступен: нет действительных расстояний до препятствия"
            ),
            "reason_code": "no_valid_samples",
            "used_count": int(environment.get("valid_count", 0)),
            "skipped_count": int(environment.get("missing_count", 0)),
            "missing_indices": list(environment.get("missing_indices") or []),
            "sample_count": int(environment.get("sample_count", 0)),
        }
    items = list(points or []) if points is not None else []
    if distances is not None:
        raw_values = list(distances)
        indices = [index for index in range(len(raw_values))]
        grid = None
        if times is not None:
            grid = _normalize_times_sequence(times)
            if grid.get("available") and len(grid.get("times") or []) == len(raw_values):
                pass
        index_map = indices
    else:
        raw_values = []
        index_map = []
        for position, point in enumerate(items):
            present, raw = _raw_point_field(point, ("clearance_m", "distance_m", "environment_distance_m"))
            raw_values.append(raw if present else None)
            index_map.append(_point_index(point, position))
        grid = normalize_time_grid(items)
    valid_items: list[tuple[int, float]] = []
    skipped_indices: list[int] = []
    for position, raw in enumerate(raw_values):
        valid = _valid_distance(raw)
        if valid is None:
            skipped_indices.append(int(index_map[position]))
        else:
            valid_items.append((position, valid))
    if not valid_items:
        return {
            **base,
            "reason": "максимум зазора недоступен: нет действительных расстояний до препятствия",
            "reason_code": "no_valid_samples",
            "used_count": 0,
            "skipped_count": len(raw_values),
            "missing_indices": skipped_indices,
            "sample_count": len(raw_values),
        }
    maximum = max(value for _, value in valid_items)
    max_position = next(position for position, value in valid_items if value == maximum)
    time_value = None
    if grid is not None and grid.get("available"):
        grid_times = grid.get("times") or []
        if max_position < len(grid_times):
            time_value = float(grid_times[max_position])
    return {
        **base,
        "available": True,
        "reason": "",
        "value": float(maximum),
        "maximum_m": float(maximum),
        "maximum_index": int(index_map[max_position]),
        "maximum_time_s": time_value,
        "used_count": len(valid_items),
        "skipped_count": len(skipped_indices),
        "missing_indices": skipped_indices,
        "sample_count": len(raw_values),
    }


# ---------------------------------------------------------------------------
# Настройки объёма и сводный блок motion_metrics
# ---------------------------------------------------------------------------


def _positive_number(raw: Any, field_name: str, *, integer: bool = False) -> float | int:
    if isinstance(raw, bool) or not isinstance(raw, (int, float)):
        raise ExperimentError(
            "INVALID_SWEPT_VOLUME_SETTINGS",
            f"Поле '{field_name}' должно быть положительным конечным числом",
            field_name,
        )
    number = float(raw)
    if not math.isfinite(number) or number <= 0.0:
        raise ExperimentError(
            "INVALID_SWEPT_VOLUME_SETTINGS",
            f"Поле '{field_name}' должно быть положительным конечным числом",
            field_name,
        )
    if integer and not number.is_integer():
        raise ExperimentError(
            "INVALID_SWEPT_VOLUME_SETTINGS",
            f"Поле '{field_name}' должно быть положительным целым числом",
            field_name,
        )
    return int(number) if integer else number


def normalize_swept_volume_settings(settings: Optional[dict]) -> dict:
    """Проверяет и дополняет настройки объёма до материализации расчёта."""
    settings = dict(settings or {})
    raw = settings.get("swept_volume")
    base = {
        "enabled": False,
        "voxel_size_m": DEFAULT_SWEPT_VOLUME_SETTINGS["voxel_size_m"],
        "origin_m": list(DEFAULT_SWEPT_VOLUME_SETTINGS["origin_m"]),
        "max_joint_step_rad": DEFAULT_SWEPT_VOLUME_SETTINGS["max_joint_step_rad"],
        "limits": dict(DEFAULT_VOLUME_LIMITS),
        "provided": raw is not None,
    }
    if raw is None:
        return base
    if not isinstance(raw, dict):
        raise ExperimentError(
            "INVALID_SWEPT_VOLUME_SETTINGS",
            "Поле 'settings.swept_volume' должно быть объектом",
            "settings.swept_volume",
        )
    allowed = {
        "enabled", "voxel_size_m", "origin_m", "max_joint_step_rad",
        "limits", "max_poses", "max_cells", "max_checks", "max_time_s",
    }
    unknown = set(raw) - allowed
    if unknown:
        raise ExperimentError(
            "INVALID_SWEPT_VOLUME_SETTINGS",
            f"Неизвестные поля settings.swept_volume: {', '.join(sorted(unknown))}",
            "settings.swept_volume",
        )
    enabled = raw.get("enabled", False)
    if not isinstance(enabled, bool):
        raise ExperimentError(
            "INVALID_SWEPT_VOLUME_SETTINGS",
            "Поле 'settings.swept_volume.enabled' должно быть логическим значением",
            "settings.swept_volume.enabled",
        )
    voxel_size = _positive_number(
        raw.get("voxel_size_m", base["voxel_size_m"]),
        "settings.swept_volume.voxel_size_m",
    )
    origin_raw = raw.get("origin_m", base["origin_m"])
    if not isinstance(origin_raw, (list, tuple)) or len(origin_raw) != 3:
        raise ExperimentError(
            "INVALID_SWEPT_VOLUME_SETTINGS",
            "Поле 'settings.swept_volume.origin_m' должно содержать ровно три конечные координаты в метрах",
            "settings.swept_volume.origin_m",
        )
    origin: list[float] = []
    for index, item in enumerate(origin_raw):
        if isinstance(item, bool) or not isinstance(item, (int, float)) or not math.isfinite(float(item)):
            raise ExperimentError(
                "INVALID_SWEPT_VOLUME_SETTINGS",
                "Поле 'settings.swept_volume.origin_m' должно содержать ровно три конечные координаты в метрах",
                f"settings.swept_volume.origin_m[{index}]",
            )
        origin.append(float(item))
    max_step = _positive_number(
        raw.get("max_joint_step_rad", base["max_joint_step_rad"]),
        "settings.swept_volume.max_joint_step_rad",
    )
    limits = dict(DEFAULT_VOLUME_LIMITS)
    raw_limits = raw.get("limits")
    if raw_limits is not None:
        if not isinstance(raw_limits, dict):
            raise ExperimentError(
                "INVALID_SWEPT_VOLUME_SETTINGS",
                "Поле 'settings.swept_volume.limits' должно быть объектом",
                "settings.swept_volume.limits",
            )
        unknown_limits = set(raw_limits) - set(DEFAULT_VOLUME_LIMITS)
        if unknown_limits:
            raise ExperimentError(
                "INVALID_SWEPT_VOLUME_SETTINGS",
                f"Неизвестные поля settings.swept_volume.limits: {', '.join(sorted(unknown_limits))}",
                "settings.swept_volume.limits",
            )
        for key, value in raw_limits.items():
            limits[key] = _positive_number(value, f"settings.swept_volume.limits.{key}", integer=key != "max_time_s")
    for key in ("max_poses", "max_cells", "max_checks", "max_time_s"):
        if key in raw:
            limits[key] = _positive_number(raw[key], f"settings.swept_volume.{key}", integer=key != "max_time_s")
    return {
        "enabled": bool(enabled),
        "voxel_size_m": float(voxel_size),
        "origin_m": origin,
        "max_joint_step_rad": float(max_step),
        "limits": limits,
        "provided": True,
    }


def normalize_motion_settings(settings: Optional[dict]) -> dict:
    """Приводит общие настройки вычислителя к каноническому виду."""
    settings = copy.deepcopy(settings or {})
    swept = normalize_swept_volume_settings(settings)
    frame_id = str(settings.get("frame_id") or "world")
    quaternion_order = str(settings.get("quaternion_order") or "xyzw")
    effective = {
        "frame_id": frame_id,
        "quaternion_order": quaternion_order,
        "swept_volume": {key: value for key, value in swept.items() if key != "provided"},
    }
    identifier = "mset_" + sha256_value(effective)[:12]
    return {
        "effective": effective,
        "swept_volume": swept,
        "settings_id": identifier,
        "frame_id": frame_id,
        "quaternion_order": quaternion_order,
    }


def _scalar_entry(key: str, *, available: bool, reason: str = "", reason_code: str = "", value: Any = None, method: str = "", parameters: Optional[dict] = None, **extra: Any) -> dict:
    return {
        "key": key,
        "available": bool(available),
        "reason": "" if available else str(reason),
        "reason_code": "" if available else str(reason_code),
        "unit": MOTION_METRIC_UNITS[key],
        "value": float(value) if available and value is not None else None,
        "method": str(method or MOTION_METHODS.get(key, "")),
        "parameters": copy.deepcopy(parameters or {}),
        **extra,
    }


def _swept_volume_unavailable(reason: str, reason_code: str, *, settings: dict, frame_id: str, settings_id: str) -> dict:
    return {
        "available": False,
        "reason": str(reason),
        "reason_code": str(reason_code),
        "unit": "м³",
        "value": None,
        "volume_m3": None,
        "method": MOTION_METHODS["swept_volume_m3"],
        "parameters": {
            "enabled": bool(settings.get("enabled", False)),
            "voxel_size_m": settings.get("voxel_size_m"),
            "origin_m": list(settings.get("origin_m") or []),
            "max_joint_step_rad": settings.get("max_joint_step_rad"),
            "limits": copy.deepcopy(settings.get("limits") or {}),
            "frame_id": frame_id,
            "settings_id": settings_id,
            "fill_rule": "центр ячейки origin + h·(index + 0.5) внутри замкнутого тела; центр на поверхности занят",
        },
        "approximation": "приближённая оценка: проверка центров может терять тонкие элементы",
        "pose_count": 0,
        "interpolated_pose_count": 0,
        "unique_cells": 0,
        "center_checks": 0,
        "grid_id": None,
        "model_identity": None,
        "tool_identity": None,
        "settings_id": settings_id,
        "frame_id": frame_id,
    }


def _swept_volume_metric(
    points: list[dict],
    *,
    settings: dict,
    frame_id: str,
    settings_id: str,
    geometry_metadata: Optional[dict],
    model: Optional[dict],
    trusted_resources: Optional[list[dict]],
) -> dict:
    if not settings.get("enabled", False):
        return _swept_volume_unavailable(
            "расчёт объёма движения отключён: требуется явное включение settings.swept_volume.enabled",
            "disabled",
            settings=settings,
            frame_id=frame_id,
            settings_id=settings_id,
        )
    metadata = geometry_metadata if isinstance(geometry_metadata, dict) else {}
    model_data = model if isinstance(model, dict) else metadata.get("model")
    if not isinstance(model_data, dict) or not model_data:
        return _swept_volume_unavailable(
            "объём движения недоступен: отсутствует подтверждённая модель попытки и её геометрия",
            "missing_model",
            settings=settings,
            frame_id=frame_id,
            settings_id=settings_id,
        )
    if model_data.get("trusted") is False:
        return _swept_volume_unavailable(
            "объём движения недоступен: внешняя ссылка недоверенного импорта отклонена",
            "untrusted_model",
            settings=settings,
            frame_id=frame_id,
            settings_id=settings_id,
        )
    configs, joint_meta = extract_joint_positions_channel(points)
    if configs is None:
        return _swept_volume_unavailable(
            f"объём движения недоступен: {joint_meta.get('reason')}",
            str(joint_meta.get("reason_code") or "joints_unavailable"),
            settings=settings,
            frame_id=frame_id,
            settings_id=settings_id,
        )
    from . import swept_volume

    resources = trusted_resources
    if resources is None:
        resources = model_data.get("resources") or metadata.get("geometry_resources") or []
    result = swept_volume.swept_volume_for_configurations(
        model_data,
        configs,
        settings=settings,
        frame_id=frame_id,
        resources=resources,
        settings_id=settings_id,
    )
    result.setdefault("settings_id", settings_id)
    result.setdefault("frame_id", frame_id)
    result["parameters"] = {
        "enabled": True,
        "voxel_size_m": settings["voxel_size_m"],
        "origin_m": list(settings["origin_m"]),
        "max_joint_step_rad": settings["max_joint_step_rad"],
        "limits": copy.deepcopy(settings["limits"]),
        "frame_id": frame_id,
        "settings_id": settings_id,
        **copy.deepcopy(result.get("parameters") or {}),
    }
    return result


def compute_motion_metrics(
    points: Any,
    settings: Optional[dict] = None,
    *,
    version: str = "raw",
    frame_id: Optional[str] = None,
    processing_version: str = "",
    geometry_metadata: Optional[dict] = None,
    model: Optional[dict] = None,
    trusted_resources: Optional[list[dict]] = None,
) -> dict:
    """Вычисляет версионированный блок motion_metrics одной версии траектории."""
    items = list(points or [])
    normalized = normalize_motion_settings(settings)
    effective_frame = str(frame_id or normalized["frame_id"])
    settings_id = normalized["settings_id"]
    time_grid = normalize_time_grid(items)
    angular = angular_acceleration_metrics(
        items,
        frame_id=effective_frame,
        quaternion_order=normalized["quaternion_order"],
        time_result=time_grid,
    )
    jerk = linear_jerk_metrics(
        items,
        frame_id=effective_frame,
        time_result=time_grid,
    )
    elbow = elbow_deviation_metrics(
        items,
        frame_id=effective_frame,
        time_result=time_grid,
    )
    clearance = max_clearance_metrics(items)
    swept = _swept_volume_metric(
        items,
        settings=normalized["swept_volume"],
        frame_id=effective_frame,
        settings_id=settings_id,
        geometry_metadata=geometry_metadata,
        model=model,
        trusted_resources=trusted_resources,
    )

    scalars: dict[str, dict] = {}
    angular_params = copy.deepcopy(angular.get("parameters") or {})
    angular_extras = {
        "frame_id": effective_frame,
        "samples": angular.get("samples") or [],
    }
    if angular.get("available"):
        for suffix, field in (
            ("peak", "peak"),
            ("mean", "mean"),
            ("rms", "rms"),
        ):
            key = f"tcp_angular_acceleration_{suffix}_rad_s2"
            scalars[key] = _scalar_entry(
                key,
                available=True,
                value=angular.get(field),
                method=angular.get("method", ""),
                parameters={**angular_params, "coverage_fraction": angular.get("coverage_fraction"), "weight_sum_s": angular.get("weight_sum_s")},
                **angular_extras,
            )
    else:
        for suffix in ("peak", "mean", "rms"):
            key = f"tcp_angular_acceleration_{suffix}_rad_s2"
            scalars[key] = _scalar_entry(
                key,
                available=False,
                reason=angular.get("reason", ""),
                reason_code=angular.get("reason_code", ""),
                method=angular.get("method", ""),
                parameters=angular_params,
                frame_id=effective_frame,
                samples=[],
            )
    jerk_params = copy.deepcopy(jerk.get("parameters") or {})
    if jerk.get("available"):
        for suffix, field in (("peak", "peak"), ("mean", "mean"), ("rms", "rms")):
            key = f"tcp_linear_jerk_{suffix}_m_s3"
            scalars[key] = _scalar_entry(
                key,
                available=True,
                value=jerk.get(field),
                method=jerk.get("method", ""),
                parameters={**jerk_params, "coverage_fraction": jerk.get("coverage_fraction"), "weight_sum_s": jerk.get("weight_sum_s")},
                frame_id=effective_frame,
                samples=jerk.get("samples") or [],
            )
        scalars["tcp_linear_jerk_squared_integral_m2_s5"] = _scalar_entry(
            "tcp_linear_jerk_squared_integral_m2_s5",
            available=True,
            value=jerk.get("integral_square"),
            method=jerk.get("method", ""),
            parameters={**jerk_params, "coverage_fraction": jerk.get("coverage_fraction"), "weight_sum_s": jerk.get("weight_sum_s")},
            frame_id=effective_frame,
        )
    else:
        for key in (
            "tcp_linear_jerk_peak_m_s3",
            "tcp_linear_jerk_mean_m_s3",
            "tcp_linear_jerk_rms_m_s3",
            "tcp_linear_jerk_squared_integral_m2_s5",
        ):
            scalars[key] = _scalar_entry(
                key,
                available=False,
                reason=jerk.get("reason", ""),
                reason_code=jerk.get("reason_code", ""),
                method=jerk.get("method", ""),
                parameters=jerk_params,
                frame_id=effective_frame,
                samples=[],
            )
    elbow_params = {
        "reference_joint": elbow.get("reference_joint"),
        "start_index": elbow.get("start_index"),
        "end_index": elbow.get("end_index"),
        "start_m": elbow.get("start_m"),
        "end_m": elbow.get("end_m"),
        "elbow_at_max_m": elbow.get("elbow_at_max_m"),
    }
    if elbow.get("available"):
        scalars["elbow_max_deviation_m"] = _scalar_entry(
            "elbow_max_deviation_m",
            available=True,
            value=elbow.get("maximum_m"),
            method=elbow.get("method", ""),
            parameters=elbow_params,
            frame_id=effective_frame,
            reference_joint=elbow.get("reference_joint"),
            index=elbow.get("index"),
            source_index=elbow.get("source_index"),
            time_s=elbow.get("time_s"),
        )
    else:
        scalars["elbow_max_deviation_m"] = _scalar_entry(
            "elbow_max_deviation_m",
            available=False,
            reason=elbow.get("reason", ""),
            reason_code=elbow.get("reason_code", ""),
            method=elbow.get("method", ""),
            parameters=elbow_params,
            frame_id=effective_frame,
            reference_joint=elbow.get("reference_joint"),
            index=elbow.get("index"),
            time_s=None,
        )
    clearance_params = {
        "used_count": clearance.get("used_count", 0),
        "skipped_count": clearance.get("skipped_count", 0),
        "sample_count": clearance.get("sample_count", 0),
        "missing_indices": clearance.get("missing_indices", []),
        "self_collisions_separate": True,
    }
    if clearance.get("available"):
        scalars["max_clearance_m"] = _scalar_entry(
            "max_clearance_m",
            available=True,
            value=clearance.get("maximum_m"),
            method=clearance.get("method", ""),
            parameters=clearance_params,
            frame_id=effective_frame,
            index=clearance.get("maximum_index"),
            time_s=clearance.get("maximum_time_s"),
        )
    else:
        scalars["max_clearance_m"] = _scalar_entry(
            "max_clearance_m",
            available=False,
            reason=clearance.get("reason", ""),
            reason_code=clearance.get("reason_code", ""),
            method=clearance.get("method", ""),
            parameters=clearance_params,
            frame_id=effective_frame,
            index=None,
            time_s=None,
        )
    swept_value = swept.get("volume_m3") if swept.get("available") else None
    scalars["swept_volume_m3"] = _scalar_entry(
        "swept_volume_m3",
        available=bool(swept.get("available")),
        reason=swept.get("reason", ""),
        reason_code=swept.get("reason_code", ""),
        value=swept_value,
        method=swept.get("method", MOTION_METHODS["swept_volume_m3"]),
        parameters=copy.deepcopy(swept.get("parameters") or {}),
        frame_id=effective_frame,
        grid_id=swept.get("grid_id"),
        pose_count=swept.get("pose_count"),
        interpolated_pose_count=swept.get("interpolated_pose_count"),
        unique_cells=swept.get("unique_cells"),
        center_checks=swept.get("center_checks"),
        model_identity=swept.get("model_identity"),
        tool_identity=swept.get("tool_identity"),
        settings_id=settings_id,
    )
    samples = []
    for sample in angular.get("samples") or []:
        samples.append({**sample, "settings_id": settings_id, "processing_version": processing_version})
    for sample in jerk.get("samples") or []:
        samples.append({**sample, "settings_id": settings_id, "processing_version": processing_version})
    block = {
        "schema_version": "iiwa-motion-metrics-v2",
        "metric_version": MOTION_VERSION,
        "processing_version": str(processing_version or ""),
        "version": str(version or "raw"),
        "settings_id": settings_id,
        "frame_id": effective_frame,
        "available": any(item.get("available") for item in scalars.values()),
        "time": copy.deepcopy(time_grid),
        "parameters": {
            "frame_id": effective_frame,
            "quaternion_order": normalized["quaternion_order"],
            "settings_id": settings_id,
            "time_tolerance_s": TIME_CONFLICT_TOLERANCE_S,
            "rotation_ambiguity_rad": ROTATION_AMBIGUITY_RAD,
            "swept_volume": {
                "enabled": bool(normalized["swept_volume"].get("enabled")),
                "voxel_size_m": normalized["swept_volume"]["voxel_size_m"],
                "origin_m": list(normalized["swept_volume"]["origin_m"]),
                "max_joint_step_rad": normalized["swept_volume"]["max_joint_step_rad"],
                "limits": copy.deepcopy(normalized["swept_volume"]["limits"]),
            },
        },
        "scalars": scalars,
        "channels": {
            "time": copy.deepcopy(time_grid),
            "tcp_linear_jerk": {
                "available": bool(jerk.get("available")),
                "reason": jerk.get("reason", ""),
                "reason_code": jerk.get("reason_code", ""),
                "sample_count": jerk.get("sample_count", 0),
            },
            "tcp_angular_acceleration": {
                "available": bool(angular.get("available")),
                "reason": angular.get("reason", ""),
                "reason_code": angular.get("reason_code", ""),
                "sample_count": angular.get("sample_count", 0),
            },
            "elbow": {
                "available": bool(elbow.get("available")),
                "reason": elbow.get("reason", ""),
                "reason_code": elbow.get("reason_code", ""),
            },
            "clearance": {
                "available": bool(clearance.get("available")),
                "reason": clearance.get("reason", ""),
                "reason_code": clearance.get("reason_code", ""),
            },
            "swept_volume": {
                "available": bool(swept.get("available")),
                "reason": swept.get("reason", ""),
                "reason_code": swept.get("reason_code", ""),
            },
        },
        "angular_acceleration": angular,
        "linear_jerk": jerk,
        "elbow_deviation": elbow,
        "max_clearance": clearance,
        "swept_volume": swept,
        "samples": samples,
        "units": dict(MOTION_METRIC_UNITS),
        "methods": dict(MOTION_METHODS),
    }
    return _safe_json(block)


__all__ = [
    "MOTION_VERSION",
    "MOTION_METRIC_KEYS",
    "MOTION_METRIC_UNITS",
    "MOTION_METHODS",
    "DEFAULT_SWEPT_VOLUME_SETTINGS",
    "DEFAULT_VOLUME_LIMITS",
    "TIME_CONFLICT_TOLERANCE_S",
    "ROTATION_AMBIGUITY_RAD",
    "resolve_point_time",
    "normalize_time_grid",
    "extract_position_channel",
    "extract_quaternion_channel",
    "extract_joint_positions_channel",
    "rotation_vector_between",
    "weighted_derivative_summary",
    "angular_acceleration_metrics",
    "linear_jerk_metrics",
    "elbow_deviation_metrics",
    "max_clearance_metrics",
    "normalize_swept_volume_settings",
    "normalize_motion_settings",
    "compute_motion_metrics",
]
