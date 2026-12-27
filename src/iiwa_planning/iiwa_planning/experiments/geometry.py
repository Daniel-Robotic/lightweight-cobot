"""Геометрия TCP, сингулярности, зазоры и технологическая точность.

Модуль работает с локальной копией снимка сцены и не изменяет живую сцену.
Все линейные величины выражены в метрах, угловые — в радианах. Отсутствующие
измерения получают причину и не заменяются нулями.

Условия применимости производных TCP: временные метки нормализуются из
``time_from_start_s`` и ROS ``time_from_start`` (секунды и наносекунды),
расхождение двух форм свыше 1 нс считается ошибкой времени; метки должны
быть конечными, строго возрастающими и не заменяться индексом точки.
Ориентации приводятся к единичной норме в порядке ``xyzw``, смена знака
кватерниона не влияет на результат. Векторное угловое ускорение требует не
менее трёх точек и неоднозначности оси при угле π, линейный рывок — не менее
четырёх точек с реальными временами. Геометрические оценки (отклонение
локтя, максимум зазора) сохраняются независимо от ошибки временной сетки.
"""

from __future__ import annotations

import copy
import math
from typing import Any, Callable, Iterable, Optional

import numpy as np

from . import motion
from .motion import weighted_derivative_summary


DEFAULT_THRESHOLDS = (0.01, 0.05, 0.10)
SERVICE_DISTANCE_SENTINEL = 1e9


class GeometryError(ValueError):
    """Ошибка геометрического расчёта с русской причиной и кодом."""

    def __init__(self, code: str, message: str):
        self.code = str(code)
        self.message = str(message)
        super().__init__(self.message)


def _finite(value: Any) -> Optional[float]:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def _norm(vector: Iterable[float]) -> float:
    return float(np.linalg.norm(np.asarray(list(vector), dtype=float)))


def _time_of(point: Any, fallback: Optional[float] = None) -> Optional[float]:
    if isinstance(point, dict):
        for key in ("time_from_start", "time", "t", "time_s"):
            if key in point:
                value = point[key]
                if isinstance(value, dict) and "sec" in value:
                    return float(value.get("sec", 0)) + float(value.get("nanosec", 0)) * 1e-9
                number = _finite(value)
                if number is not None:
                    return number
        return fallback
    for key in ("time_from_start", "time", "t", "time_s"):
        if hasattr(point, key):
            value = getattr(point, key)
            if hasattr(value, "sec"):
                return float(value.sec) + float(getattr(value, "nanosec", 0)) * 1e-9
            number = _finite(value)
            if number is not None:
                return number
    return fallback


def _extract_quaternion(value: Any) -> Optional[np.ndarray]:
    """Извлекает кватернион (x,y,z,w) из словаря/объекта или позы."""
    if value is None:
        return None
    if isinstance(value, dict) and "orientation" in value:
        value = value["orientation"]
    raw = None
    if isinstance(value, (list, tuple, np.ndarray)) and len(value) == 4:
        raw = list(value)
    elif isinstance(value, dict):
        keys = ("qx", "qy", "qz", "qw")
        if all(k in value for k in keys):
            raw = [value[k] for k in keys]
        elif all(k in value for k in ("x", "y", "z", "w")):
            raw = [value[k] for k in ("x", "y", "z", "w")]
    else:
        if all(hasattr(value, k) for k in ("x", "y", "z", "w")):
            raw = [getattr(value, k) for k in ("x", "y", "z", "w")]
    if raw is None:
        return None
    q = np.asarray([float(v) for v in raw], dtype=float)
    if not np.all(np.isfinite(q)):
        return None
    norm = float(np.linalg.norm(q))
    if norm <= 1e-15:
        return None
    return q / norm


def _extract_position(value: Any) -> Optional[np.ndarray]:
    if value is None:
        return None
    if isinstance(value, dict) and "position" in value:
        value = value["position"]
    if isinstance(value, (list, tuple, np.ndarray)) and len(value) >= 3:
        arr = np.asarray([float(v) for v in list(value)[:3]], dtype=float)
    elif isinstance(value, dict) and all(k in value for k in ("x", "y", "z")):
        arr = np.asarray([value["x"], value["y"], value["z"]], dtype=float)
    elif all(hasattr(value, k) for k in ("x", "y", "z")):
        arr = np.asarray([getattr(value, "x"), getattr(value, "y"), getattr(value, "z")], dtype=float)
    else:
        return None
    if not np.all(np.isfinite(arr)):
        return None
    return arr


def quaternion_rotation_angle(q1: Any, q2: Any) -> float:
    """Кратчайший угол относительного поворота; смена знака q не меняет угол."""
    a = _extract_quaternion(q1)
    b = _extract_quaternion(q2)
    if a is None or b is None:
        raise GeometryError("INVALID_QUATERNION", "Кватернион должен содержать четыре конечных числа")
    dot = min(1.0, max(-1.0, abs(float(np.dot(a, b)))))
    return 2.0 * math.acos(dot)


def quaternion_from_rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Кватернион ZYX из углов крена, тангажа и рыскания."""
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return np.asarray(
        [
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy,
        ],
        dtype=float,
    )


def _derivative_stats(values: list[np.ndarray], times: list[float], kind: str) -> dict:
    """Скорости/ускорения TCP по фактической сетке и пики."""
    n = len(values)
    if n < 2 or len(times) != n:
        return {
            "available": False,
            "reason": "недостаточно точек или временных меток",
            "values": [],
        }
    point_values: list[np.ndarray] = []
    intervals: list[list[float]] = []
    weights: list[float] = []
    for index in range(n - 1):
        dt = times[index + 1] - times[index]
        if dt <= 0.0:
            return {"available": False, "reason": "временные метки не возрастают", "values": []}
        rate = (values[index + 1] - values[index]) / dt
        intervals.append([float(v) for v in rate])
        weights.append(dt)
        point_values.append(rate)
    # Точечные значения: среднее соседних интервалов, на концах — крайний интервал.
    if len(intervals) == 1:
        point = [intervals[0]]
    else:
        point = [intervals[0]]
        for index in range(1, len(intervals)):
            point.append([0.5 * (intervals[index - 1][j] + intervals[index][j]) for j in range(len(intervals[0]))])
        point.append(intervals[-1])
    magnitudes = [float(np.linalg.norm(row)) for row in point]
    peak = max(magnitudes) if magnitudes else 0.0
    peak_index = magnitudes.index(peak) if magnitudes else None
    duration = times[-1] - times[0]
    mean_abs = sum(magnitudes) / len(magnitudes) if magnitudes else None
    rms = math.sqrt(sum(v * v for v in magnitudes) / len(magnitudes)) if magnitudes else None
    integral_sq = sum(
        weights[i] * sum(v * v for v in intervals[i]) for i in range(len(intervals))
    )
    return {
        "available": True,
        "kind": "point_and_interval",
        "method": "конечные разности по фактическому времени",
        "values": [[float(v) for v in row] for row in point],
        "interval_values": intervals,
        "magnitudes": magnitudes,
        "peak": peak,
        "peak_time_s": times[peak_index] if peak_index is not None else None,
        "mean_abs": mean_abs,
        "rms": rms,
        "integral_square": float(integral_sq),
        "rms_over_duration": math.sqrt(integral_sq / duration) if duration > 0 else None,
    }


def tcp_metrics(
    points: Any,
    *,
    positions: Optional[list[Any]] = None,
    orientations: Optional[list[Any]] = None,
    frame_id: str = "world",
    settings: Optional[dict] = None,
) -> dict:
    """Считает путь, ориентацию, скорости и ускорения TCP по точкам.

    Точки могут содержать поля ``tcp_position``/``tcp`` и
    ``tcp_orientation``/``quaternion``. Альтернативно передаются отдельные
    массивы positions и orientations.
    """
    settings = dict(settings or {})
    items = points if isinstance(points, (list, tuple)) else []
    if not items and positions is None:
        raise GeometryError("INVALID_TCP_POINTS", "Не переданы точки TCP")
    pos_list: list[np.ndarray] = []
    quat_list: list[Optional[np.ndarray]] = []
    count = len(positions) if positions is not None else len(items)
    for index in range(count):
        item = items[index] if index < len(items) else None
        if positions is not None:
            pos = _extract_position(positions[index])
        else:
            pos = None
            if isinstance(item, dict):
                for key in ("tcp_position", "tcp", "position", "positions"):
                    if key in item:
                        pos = _extract_position(item[key])
                        if pos is not None:
                            break
            else:
                for key in ("tcp_position", "tcp", "position"):
                    if hasattr(item, key):
                        pos = _extract_position(getattr(item, key))
                        if pos is not None:
                            break
        if pos is None:
            raise GeometryError("INVALID_TCP_POSITION", f"Точка TCP {index} не содержит трёх координат")
        pos_list.append(pos)
        if orientations is not None:
            quat = _extract_quaternion(orientations[index])
        else:
            quat = None
            if isinstance(item, dict):
                for key in ("tcp_orientation", "orientation", "quaternion", "quat"):
                    if key in item:
                        quat = _extract_quaternion(item[key])
                        if quat is not None:
                            break
            else:
                for key in ("tcp_orientation", "orientation", "quaternion"):
                    if hasattr(item, key):
                        quat = _extract_quaternion(getattr(item, key))
                        if quat is not None:
                            break
        quat_list.append(quat)
    time_grid = motion.normalize_time_grid(items[:count]) if positions is None else motion.normalize_time_grid(items[:count]) if items else {
        "available": False,
        "times": [],
        "reason": "временные метки не переданы",
        "reason_code": "time_missing",
        "index": 0,
    }
    times_ok = bool(time_grid.get("available"))
    times = [float(value) for value in (time_grid.get("times") or [])] if times_ok else []
    time_reason = str(time_grid.get("reason") or "")
    time_index = time_grid.get("index")
    if time_reason and time_index is not None and f" точке {time_index}" not in time_reason:
        time_reason = f"{time_reason} (точка {time_index})"
    orientation_values: list[Optional[float]] = [None]
    orientation_increments: list[float] = []
    for index in range(1, count):
        q0, q1 = quat_list[index - 1], quat_list[index]
        if q0 is not None and q1 is not None:
            increment = quaternion_rotation_angle(q0, q1)
            orientation_increments.append(increment)
            orientation_values.append(increment)
        else:
            orientation_increments = []
            orientation_values = []
            break
    total_angle = sum(orientation_increments) if orientation_increments else None
    if positions is None:
        analysis_points = items[:count]
    else:
        analysis_points = [
            {
                "index": index,
                "time_from_start_s": times[index] if times_ok and index < len(times) else None,
                "tcp_position": positions[index],
                "tcp_orientation": orientations[index] if orientations is not None else None,
            }
            for index in range(count)
        ]
    angular_acceleration = motion.angular_acceleration_metrics(
        analysis_points,
        frame_id=frame_id,
        quaternion_order=str(settings.get("quaternion_order") or "xyzw"),
        time_result=time_grid,
    )
    linear_jerk = motion.linear_jerk_metrics(
        analysis_points,
        frame_id=frame_id,
        time_result=time_grid,
    )
    # Позиции уже проверены и нормализованы в pos_list.
    return _tcp_payload(
        frame_id=frame_id,
        times=times,
        positions=pos_list,
        quats=quat_list,
        has_valid_time=times_ok,
        orientation_angle_total=total_angle,
        orientation_angle_increments=orientation_increments,
        settings=settings,
        time_reason=time_reason,
        angular_acceleration=angular_acceleration,
        linear_jerk=linear_jerk,
    )


def _tcp_payload(
    *,
    frame_id: str,
    times: list[float],
    positions: list[np.ndarray],
    quats: list[Optional[np.ndarray]],
    has_valid_time: bool,
    orientation_angle_total: Optional[float],
    orientation_angle_increments: list[float],
    settings: dict,
    time_reason: str = "",
    angular_acceleration: Optional[dict] = None,
    linear_jerk: Optional[dict] = None,
) -> dict:
    """Собирает показатели TCP после извлечения массивов."""
    path_length = 0.0
    for index in range(len(positions) - 1):
        path_length += float(np.linalg.norm(positions[index + 1] - positions[index]))
    direct = float(np.linalg.norm(positions[-1] - positions[0])) if positions else 0.0
    duration = (times[-1] - times[0]) if times else None
    orientation_available = bool(quats) and all(q is not None for q in quats)
    result: dict = {
        "available": True,
        "frame_id": str(frame_id),
        "method": "относительные повороты с кратчайшим углом; производные конечными разностями",
        "point_count": len(positions),
        "length_m": path_length,
        "direct_displacement_m": direct,
        "displacement_to_length": (direct / path_length) if path_length > 0.0 else None,
        "displacement_to_length_reason": "" if path_length > 0.0 else "нулевой путь TCP",
        "duration_s": duration if has_valid_time else None,
        "orientation": {
            "available": orientation_available,
            "reason": "" if orientation_available else "ориентации TCP не заданы",
            "total_angle_rad": orientation_angle_total if orientation_available else None,
            "increment_angles_rad": list(orientation_angle_increments) if orientation_available else [],
            "peak_increment_rad": max(orientation_angle_increments, default=0.0) if orientation_available else None,
            "mean_increment_rad": (
                sum(orientation_angle_increments) / len(orientation_angle_increments)
                if orientation_available and orientation_angle_increments else None
            ),
            "rms_increment_rad": (
                math.sqrt(sum(v * v for v in orientation_angle_increments) / len(orientation_angle_increments))
                if orientation_available and orientation_angle_increments else None
            ),
        },
        "units": {
            "length_m": "м",
            "direct_displacement_m": "м",
            "duration_s": "с",
            "velocity": "м/с",
            "acceleration": "м/с²",
            "jerk": "м/с³",
            "angle": "рад",
            "angular_velocity": "рад/с",
            "angular_acceleration": "рад/с²",
        },
    }
    if not has_valid_time:
        reason = time_reason or "временные метки отсутствуют или не возрастают"
        result["linear"] = {
            "available": False,
            "reason": reason,
        }
        result["angular"] = {
            "available": False,
            "reason": reason,
        }
        if angular_acceleration is not None:
            result["angular"]["angular_acceleration"] = angular_acceleration
            result["angular_acceleration"] = angular_acceleration
        if linear_jerk is not None:
            result["linear"]["jerk"] = linear_jerk
            result["linear_jerk"] = linear_jerk
        return result
    linear = _derivative_stats(positions, times, "linear")
    result["linear"] = {
        **linear,
        "peak_velocity_m_s": linear.get("peak") if linear.get("available") else None,
        "peak_acceleration_m_s2": None,
        "velocity_rms_m_s": linear.get("rms") if linear.get("available") else None,
        "integral_square_velocity": linear.get("integral_square") if linear.get("available") else None,
    }
    if linear.get("available") and len(linear.get("interval_values", [])) >= 2:
        # Ускорение — производная интервальной скорости по времени.
        interval_vals = [np.asarray(row, dtype=float) for row in linear["interval_values"]]
        mid_times = [
            0.5 * (times[i] + times[i + 1]) for i in range(len(times) - 1)
        ]
        acc_peaks = []
        acc_rms = []
        acc_mags = []
        for i in range(len(interval_vals) - 1):
            dt = mid_times[i + 1] - mid_times[i]
            if dt <= 0:
                continue
            acc = (interval_vals[i + 1] - interval_vals[i]) / dt
            mag = float(np.linalg.norm(acc))
            acc_mags.append(mag)
        if acc_mags:
            result["linear"]["peak_acceleration_m_s2"] = max(acc_mags)
            result["linear"]["acceleration_rms_m_s2"] = math.sqrt(sum(v * v for v in acc_mags) / len(acc_mags))
            result["linear"]["acceleration_method"] = "конечная разность интервальных скоростей"
    if orientation_available and len(orientation_angle_increments) == len(times) - 1:
        angular_rates = []
        for i in range(len(orientation_angle_increments)):
            dt = times[i + 1] - times[i]
            if dt > 0:
                angular_rates.append(abs(orientation_angle_increments[i]) / dt)
        angular_block = {
            "available": True,
            "peak_angular_velocity_rad_s": max(angular_rates, default=0.0),
            "mean_angular_velocity_rad_s": (
                sum(angular_rates) / len(angular_rates) if angular_rates else None
            ),
            "rms_angular_velocity_rad_s": (
                math.sqrt(sum(v * v for v in angular_rates) / len(angular_rates))
                if angular_rates else None
            ),
            "angular_acceleration": angular_acceleration or {
                "available": False,
                "reason": "недостаточно измерений для оценки углового ускорения",
            },
        }
        result["angular"] = angular_block
    else:
        result["angular"] = {
            "available": False,
            "reason": "ориентация или временная шкала недоступна",
        }
        if angular_acceleration is not None:
            result["angular"]["angular_acceleration"] = angular_acceleration
    if angular_acceleration is not None:
        result["angular_acceleration"] = angular_acceleration
    if linear_jerk is not None:
        result["linear"]["jerk"] = linear_jerk
        result["linear_jerk"] = linear_jerk
    result["motion_scalars"] = {
        "tcp_angular_acceleration_peak_rad_s2": (
            angular_acceleration.get("peak")
            if angular_acceleration and angular_acceleration.get("available") else None
        ),
        "tcp_angular_acceleration_mean_rad_s2": (
            angular_acceleration.get("mean")
            if angular_acceleration and angular_acceleration.get("available") else None
        ),
        "tcp_angular_acceleration_rms_rad_s2": (
            angular_acceleration.get("rms")
            if angular_acceleration and angular_acceleration.get("available") else None
        ),
        "tcp_linear_jerk_peak_m_s3": (
            linear_jerk.get("peak")
            if linear_jerk and linear_jerk.get("available") else None
        ),
        "tcp_linear_jerk_mean_m_s3": (
            linear_jerk.get("mean")
            if linear_jerk and linear_jerk.get("available") else None
        ),
        "tcp_linear_jerk_rms_m_s3": (
            linear_jerk.get("rms")
            if linear_jerk and linear_jerk.get("available") else None
        ),
        "tcp_linear_jerk_squared_integral_m2_s5": (
            linear_jerk.get("integral_square")
            if linear_jerk and linear_jerk.get("available") else None
        ),
    }
    return result


def jacobian_singularities(
    jacobians: Any,
    *,
    times: Optional[list[float]] = None,
    frame_id: str = "world",
    characteristic_length_m: Optional[float] = None,
    rank_tolerance: Optional[float] = None,
    row_order: tuple[str, ...] = ("vx", "vy", "vz", "wx", "wy", "wz"),
) -> dict:
    """Сингулярные числа, обусловленность и манипулируемость Якобианов.

    Линейные строки делятся на явную характерную длину в метрах, чтобы
    смешать линейные и угловые единицы. Несовместимые нормировки отклоняются
    при сравнении.
    """
    if characteristic_length_m is None:
        characteristic_length_m = 0.5
    length = float(characteristic_length_m)
    if not math.isfinite(length) or length <= 0.0:
        raise GeometryError("INVALID_CHARACTERISTIC_LENGTH", "Характерная длина должна быть положительным числом метров")
    tolerance = float(rank_tolerance if rank_tolerance is not None else 1e-9)
    if tolerance <= 0.0 or not math.isfinite(tolerance):
        raise GeometryError("INVALID_RANK_TOLERANCE", "Порог ранга должен быть положительным числом")
    matrices: list[np.ndarray]
    if isinstance(jacobians, np.ndarray) and jacobians.ndim == 2:
        matrices = [jacobians.astype(float)]
    elif isinstance(jacobians, (list, tuple)):
        if jacobians and not isinstance(jacobians[0], (list, tuple, np.ndarray)):
            matrices = [np.asarray(jacobians, dtype=float)]
        else:
            matrices = [np.asarray(item, dtype=float) for item in jacobians]
    elif isinstance(jacobians, dict) and "jacobian" in jacobians:
        matrices = [np.asarray(jacobians["jacobian"], dtype=float)]
    else:
        raise GeometryError("INVALID_JACOBIAN", "Якобиан должен быть матрицей 6×N или списком матриц")
    points = []
    global_min = None
    global_cond = None
    global_manip = None
    max_manip = None
    min_singular = None
    min_singular_idx = None
    max_condition = None
    for index, matrix in enumerate(matrices):
        if matrix.ndim != 2 or matrix.shape[0] != 6:
            raise GeometryError("INVALID_JACOBIAN", "Якобиан должен иметь шесть строк")
        if not np.all(np.isfinite(matrix)):
            raise GeometryError("INVALID_JACOBIAN", "Якобиан содержит нечисловое значение")
        normalized_matrix = matrix.copy()
        normalized_matrix[:3, :] = normalized_matrix[:3, :] / length
        singular_values = np.linalg.svd(normalized_matrix, compute_uv=False)
        singular_values = np.sort(singular_values)[::-1]
        rank = int(np.sum(singular_values > tolerance))
        full_rank = rank == min(matrix.shape)
        minimum_sv = float(singular_values[-1]) if len(singular_values) else 0.0
        condition = float(singular_values[0] / minimum_sv) if full_rank and minimum_sv > tolerance else None
        manipulability = float(np.prod(singular_values[: min(matrix.shape)])) if full_rank else 0.0
        point = {
            "index": index,
            "time_s": times[index] if times is not None and index < len(times) else None,
            "singular_values": [float(v) for v in singular_values],
            "minimum_singular_value": minimum_sv,
            "maximum_singular_value": float(singular_values[0]) if len(singular_values) else 0.0,
            "rank": rank,
            "full_rank": bool(full_rank),
            "rank_deficient": not full_rank,
            "condition_number": condition,
            "condition_reason": "" if condition is not None else "потеря ранга: конечное число обусловленности отсутствует",
            "manipulability_yoshikawa": manipulability,
            "frame_id": str(frame_id),
            "characteristic_length_m": length,
            "row_order": list(row_order),
        }
        points.append(point)
        if global_min is None or minimum_sv < global_min:
            global_min = minimum_sv
            min_singular = {
                "index": index,
                "time_s": point["time_s"],
                "value": minimum_sv,
            }
        if condition is None:
            max_condition = None
        elif max_condition is not None or all(p["condition_number"] is not None for p in points):
            max_condition = max(max_condition or 0.0, condition)
        if manipulability is not None:
            if global_manip is None or manipulability < global_manip:
                global_manip = manipulability
            if max_manip is None or manipulability > max_manip:
                max_manip = manipulability
    any_rank_loss = any(point["rank_deficient"] for point in points)
    return {
        "available": bool(points),
        "frame_id": str(frame_id),
        "row_order": list(row_order),
        "characteristic_length_m": length,
        "rank_tolerance": tolerance,
        "normalization": "линейные строки разделены на характерную длину",
        "points": points,
        "global": {
            "minimum_singular_value": global_min,
            "minimum_singular_at": min_singular,
            "condition_number_max": None if any_rank_loss else max_condition,
            "condition_number_available": not any_rank_loss,
            "condition_reason": "в выборке есть потеря ранга" if any_rank_loss else "",
            "manipulability_min": global_manip,
            "manipulability_max": max_manip,
            "mean_manipulability": (
                sum(p["manipulability_yoshikawa"] for p in points) / len(points)
                if points else None
            ),
            "rank_deficient_count": sum(1 for p in points if p["rank_deficient"]),
        },
    }


def compare_singularity_metrics(first: dict, second: dict) -> bool:
    """Сравнивает нормировки; несовместимые показатели отклоняются."""
    keys = ("characteristic_length_m", "row_order", "frame_id", "normalization")
    for key in keys:
        if first.get(key) != second.get(key):
            raise GeometryError(
                "INCOMPATIBLE_SINGULARITY_NORMALIZATION",
                f"Нельзя сравнивать сингулярности с разной нормировкой по полю '{key}'",
            )
    return True


def _valid_distance(value: Any) -> Optional[float]:
    number = _finite(value)
    if number is None:
        return None
    if number < 0.0 or number >= SERVICE_DISTANCE_SENTINEL:
        return None
    return number


def _time_below_interpolated(values: list[Optional[float]], times: list[float], threshold: float) -> tuple[Optional[float], Optional[float]]:
    """Интегрирует время ниже порога с линейной интерполяцией пересечений."""
    if len(times) != len(values) or len(times) < 2:
        return None, None
    total = 0.0
    valid_duration = 0.0
    for index in range(len(times) - 1):
        dt = times[index + 1] - times[index]
        if dt <= 0.0:
            continue
        a, b = values[index], values[index + 1]
        if a is None or b is None:
            continue
        valid_duration += dt
        below_a = a < threshold
        below_b = b < threshold
        if below_a and below_b:
            total += dt
        elif not below_a and not below_b:
            continue
        else:
            if b == a:
                continue
            crossing = (threshold - a) / (b - a)
            crossing = min(1.0, max(0.0, crossing))
            if below_a:
                total += dt * crossing
            else:
                total += dt * (1.0 - crossing)
    if valid_duration <= 0.0:
        return None, None
    return total, total / valid_duration


def clearance_metrics(
    distances: list[Any],
    *,
    times: Optional[list[Any]] = None,
    thresholds: Optional[Iterable[float]] = None,
    collisions: Optional[list[Any]] = None,
    nearest_bodies: Optional[list[Any]] = None,
    self_distances: Optional[list[Any]] = None,
    self_collisions: Optional[list[Any]] = None,
    measurement_resolution_m: Optional[float] = None,
    method: str = "collision_distance_sampling",
    settings: Optional[dict] = None,
) -> dict:
    """Строит профиль зазоров раздельно для окружения и самоколлизий."""
    settings = dict(settings or {})
    threshold_values = [float(v) for v in (thresholds if thresholds is not None else settings.get("thresholds", DEFAULT_THRESHOLDS))]
    threshold_values = sorted({v for v in threshold_values if math.isfinite(v) and v >= 0.0})
    raw_distances = list(distances)
    parsed_times: list[float] = []
    if times is not None:
        for item in times:
            if isinstance(item, dict) and "sec" in item:
                parsed_times.append(float(item.get("sec", 0)) + float(item.get("nanosec", 0)) * 1e-9)
            elif hasattr(item, "sec"):
                parsed_times.append(float(item.sec) + float(getattr(item, "nanosec", 0)) * 1e-9)
            else:
                number = _finite(item)
                parsed_times.append(number if number is not None else float("nan"))
    else:
        parsed_times = [float(index) for index in range(len(raw_distances))]

    def block(values: list[Any], collision_flags: Optional[list[Any]], label: str) -> dict:
        clean: list[Optional[float]] = []
        missing_indices = []
        for index, value in enumerate(values):
            valid = _valid_distance(value)
            if valid is None:
                missing_indices.append(index)
            clean.append(valid)
        valid_pairs = [
            (parsed_times[i] if i < len(parsed_times) else float(i), clean[i])
            for i in range(len(clean)) if clean[i] is not None
        ]
        valid_values = [pair[1] for pair in valid_pairs]
        source_collision = collision_flags is not None
        collision_count = 0
        if collision_flags is not None:
            for i in range(min(len(collision_flags), len(clean))):
                if clean[i] is not None and bool(collision_flags[i]):
                    collision_count += 1
        if not valid_values:
            return {
                "available": False,
                "reason": "все измерения отсутствуют или служебные значения исключены",
                "missing_indices": missing_indices,
                "valid_count": 0,
                "used_count": 0,
                "missing_count": len(missing_indices),
                "skipped_count": len(missing_indices),
                "sample_count": len(values),
                "start_distance_m": None,
                "end_distance_m": None,
                "minimum_m": None,
                "maximum_m": None,
                "maximum_index": None,
                "maximum_time_s": None,
                "measurement_resolution_m": measurement_resolution_m,
                "method": method,
                "collision_source": "collision_check" if source_collision else "distance_zero_only",
                "collision_count": collision_count,
                "collision_detected": collision_count > 0 if source_collision else any(v == 0.0 for v in valid_values),
            }
        arr = np.asarray(valid_values, dtype=float)
        min_value = float(np.min(arr))
        min_index_in_valid = int(np.argmin(arr))
        min_index = next(i for i in range(len(clean)) if clean[i] == min_value)
        max_value = float(np.max(arr))
        max_index = next(i for i in range(len(clean)) if clean[i] == max_value)
        mean_value = float(np.mean(arr))
        median_value = float(np.median(arr))
        # Линейные квантили с индексом (n-1)p.
        def quantile(p: float) -> float:
            if len(arr) == 1:
                return float(arr[0])
            position = (len(arr) - 1) * p
            lower = int(math.floor(position))
            upper = int(math.ceil(position))
            if lower == upper:
                return float(arr[lower])
            fraction = position - lower
            return float(arr[lower] * (1.0 - fraction) + arr[upper] * fraction)

        threshold_block = {}
        for threshold in threshold_values:
            below = sum(1 for v in valid_values if v < threshold)
            time_s, time_fraction = _time_below_interpolated(clean, parsed_times, threshold)
            threshold_block[str(threshold)] = {
                "point_count_below": below,
                "point_fraction_below": below / len(valid_values),
                "time_below_s": time_s,
                "time_fraction_below": time_fraction,
                "interpolation": "линейное пересечение порога на фактических интервалах времени",
            }
        nearest = None
        if nearest_bodies is not None and len(nearest_bodies) > min_index:
            candidate = nearest_bodies[min_index]
            if candidate is not None:
                nearest = copy.deepcopy(candidate)
        return {
            "available": True,
            "sample_count": len(values),
            "valid_count": len(valid_values),
            "used_count": len(valid_values),
            "missing_count": len(missing_indices),
            "skipped_count": len(missing_indices),
            "missing_indices": missing_indices,
            "measurement_resolution_m": measurement_resolution_m,
            "method": method,
            "warning": "дискретная проверка без гарантии безопасности между точками",
            "start_distance_m": valid_values[0],
            "end_distance_m": valid_values[-1],
            "minimum_m": min_value,
            "minimum_index": min_index,
            "minimum_time_s": parsed_times[min_index] if min_index < len(parsed_times) else None,
            "maximum_m": max_value,
            "maximum_index": max_index,
            "maximum_time_s": parsed_times[max_index] if max_index < len(parsed_times) else None,
            "mean_m": mean_value,
            "median_m": median_value,
            "p05_m": quantile(0.05),
            "p10_m": quantile(0.10),
            "p25_m": quantile(0.25),
            "collision_source": "collision_check" if source_collision else "distance_zero_only",
            "collision_count": collision_count,
            "collision_detected": collision_count > 0 if source_collision else any(v == 0.0 for v in valid_values),
            "collision_fraction_points": (
                collision_count / len(valid_values) if source_collision else None
            ),
            "nearest_bodies": nearest,
            "thresholds": threshold_block,
            "threshold_interpolation": "линейная интерполяция пересечения порога",
            "quantile_method": "линейный квантиль (n-1)p",
        }

    environment = block(raw_distances, collisions, "environment")
    self_block = block(
        list(self_distances or []),
        self_collisions,
        "self_collision",
    ) if self_distances is not None else {
        "available": False,
        "reason": "измерения самоколлизий не переданы",
    }
    return {
        "environment": environment,
        "self_collisions": self_block,
        "max_clearance_m": environment.get("maximum_m") if environment.get("available") else None,
        "measurement_resolution_m": measurement_resolution_m,
        "warning": "между точками дискретной проверки безопасность не гарантируется",
        "units": {"distance": "м", "time": "с"},
        "method": method,
        "thresholds_m": threshold_values,
    }


def deviation_from_line(points: Any, line_point: Any, direction: Any) -> np.ndarray:
    """Расстояния точек до бесконечной прямой."""
    line = np.asarray(line_point, dtype=float)
    axis = np.asarray(direction, dtype=float)
    norm = float(np.linalg.norm(axis))
    if norm <= 0.0:
        raise GeometryError("INVALID_LINE", "Направляющий вектор прямой не может быть нулевым")
    axis = axis / norm
    result = []
    for point in np.asarray(points, dtype=float):
        delta = point - line
        perpendicular = delta - np.dot(delta, axis) * axis
        result.append(float(np.linalg.norm(perpendicular)))
    return np.asarray(result, dtype=float)


def deviation_from_plane(points: Any, plane_point: Any, normal: Any) -> np.ndarray:
    """Расстояния точек до плоскости."""
    origin = np.asarray(plane_point, dtype=float)
    axis = np.asarray(normal, dtype=float)
    norm = float(np.linalg.norm(axis))
    if norm <= 0.0:
        raise GeometryError("INVALID_PLANE", "Нормаль плоскости не может быть нулевой")
    axis = axis / norm
    return np.asarray([abs(float(np.dot(np.asarray(point, dtype=float) - origin, axis))) for point in np.asarray(points, dtype=float)])


def deviation_from_reference(points: Any, reference_points: Any) -> np.ndarray:
    """Расстояния до ближайших точек эталонного пути."""
    pts = np.asarray(points, dtype=float)
    ref = np.asarray(reference_points, dtype=float)
    if ref.ndim != 2 or ref.shape[1] != pts.shape[1]:
        raise GeometryError("INVALID_REFERENCE", "Эталонный путь не согласован по размерности")
    result = []
    for point in pts:
        distances = np.linalg.norm(ref - point, axis=1)
        result.append(float(np.min(distances)))
    return np.asarray(result, dtype=float)


def _violation_summary(measurements: np.ndarray, times: Optional[list[float]], tolerance: Optional[float], label: str) -> dict:
    """Максимум, RMS и время/точки вне допуска; без допуска вывод отсутствует."""
    if tolerance is None:
        return {
            "available": False,
            "reason": f"допуск для '{label}' не задан: вывод о соответствии отсутствует",
            "maximum": None,
            "rms": None,
            "violation_point": None,
            "violation_magnitude": None,
            "time_outside_tolerance_s": None,
            "point_fraction_outside": None,
        }
    tol = float(tolerance)
    if not math.isfinite(tol) or tol < 0.0:
        raise GeometryError("INVALID_TOLERANCE", "Допуск должен быть неотрицательным конечным числом")
    values = np.asarray(measurements, dtype=float)
    if values.size == 0:
        return {"available": False, "reason": "измерения отсутствуют", "maximum": None, "rms": None}
    maximum = float(np.max(values))
    rms = float(np.sqrt(np.mean(values ** 2)))
    violation_index = int(np.argmax(values))
    outside = values > tol
    point_fraction = float(np.mean(outside))
    time_outside = None
    if times is not None and len(times) == len(values) and len(times) >= 2:
        # Время вне допуска вычисляется линейным пересечением порога.
        time_outside, _ = _time_below_interpolated(
            [-float(value) for value in values],
            [float(t) for t in times],
            -float(tol),
        )
    return {
        "available": True,
        "tolerance": tol,
        "maximum": maximum,
        "rms": rms,
        "violation_point": violation_index,
        "violation_magnitude": maximum,
        "violation_time_s": times[violation_index] if times is not None and violation_index < len(times) else None,
        "time_outside_tolerance_s": time_outside,
        "point_fraction_outside": point_fraction,
        "conforms": bool(maximum <= tol + 1e-15),
    }


def accuracy_metrics(
    *,
    final_position: Any = None,
    target_position: Any = None,
    final_orientation: Any = None,
    target_orientation: Any = None,
    final_joints: Optional[list[float]] = None,
    target_joints: Optional[list[float]] = None,
    tcp_points: Optional[Any] = None,
    times: Optional[list[float]] = None,
    reference: Optional[dict] = None,
    tolerances: Optional[dict] = None,
    feed_rate: Optional[list[float]] = None,
    target_feed_rate: Optional[float] = None,
) -> dict:
    """Оценивает точность в конечной точке, отклонения и подачу.

    Планирование может быть успешным, а операция — не соответствовать допуску.
    Без эталона или допуска соответствующий вывод не формируется.
    """
    tolerances = dict(tolerances or {})
    result: dict = {
        "available": True,
        "units": {"position": "м", "orientation": "рад", "joints": "рад", "time": "с"},
        "position": None,
        "orientation": None,
        "joints": None,
        "line": None,
        "plane": None,
        "reference_path": None,
        "feed_rate": None,
    }
    if final_position is not None or target_position is not None:
        if final_position is not None and target_position is not None:
            actual = _extract_position(final_position)
            target = _extract_position(target_position)
            if actual is None or target is None:
                raise GeometryError("INVALID_POSITION", "Координаты положения должны содержать три числа")
            error = float(np.linalg.norm(actual - target))
            tolerance = tolerances.get("position_m")
            result["position"] = _violation_summary(
                np.asarray([error]), None, tolerance, "position_m"
            )
            result["position"]["final_error_m"] = error
        else:
            result["position"] = {"available": False, "reason": "нет фактической или целевой позиции"}
    if final_orientation is not None or target_orientation is not None:
        if final_orientation is not None and target_orientation is not None:
            error = quaternion_rotation_angle(final_orientation, target_orientation)
            tolerance = tolerances.get("orientation_rad")
            result["orientation"] = _violation_summary(
                np.asarray([error]), None, tolerance, "orientation_rad"
            )
            result["orientation"]["final_error_rad"] = error
        else:
            result["orientation"] = {"available": False, "reason": "нет фактической или целевой ориентации"}
    if final_joints is not None or target_joints is not None:
        if final_joints is not None and target_joints is not None:
            actual = np.asarray(final_joints, dtype=float)
            target = np.asarray(target_joints, dtype=float)
            if actual.shape != (7,) or target.shape != (7,):
                raise GeometryError("INVALID_JOINTS", "Ошибки суставов требуют семи положений")
            errors = np.abs(actual - target)
            tolerance = tolerances.get("joints_rad", tolerances.get("joint_position_rad"))
            summary = _violation_summary(errors, None, tolerance, "joints_rad")
            summary["final_errors_rad"] = [float(v) for v in errors]
            result["joints"] = summary
        else:
            result["joints"] = {"available": False, "reason": "нет фактических или целевых положений суставов"}
    if tcp_points is not None and times is not None:
        points = np.asarray(tcp_points, dtype=float)
        if points.ndim != 2 or points.shape[0] == 0:
            raise GeometryError("INVALID_TCP_POINTS", "Точки TCP должны быть непустым массивом")
        if reference:
            kind = str(reference.get("type") or reference.get("kind") or "").lower()
            if kind in ("line", "линия"):
                line_point = reference.get("point", reference.get("origin"))
                direction = reference.get("direction")
                if line_point is None or direction is None:
                    raise GeometryError("INVALID_REFERENCE", "Для эталонной линии нужны point и direction")
                deviations = deviation_from_line(points, line_point, direction)
                result["line"] = _violation_summary(
                    deviations, times, tolerances.get("line_m"),
                    "line_m",
                )
            elif kind in ("plane", "плоскость"):
                plane_point = reference.get("point", reference.get("origin"))
                normal = reference.get("normal")
                if plane_point is None or normal is None:
                    raise GeometryError("INVALID_REFERENCE", "Для эталонной плоскости нужны point и normal")
                deviations = deviation_from_plane(points, plane_point, normal)
                result["plane"] = _violation_summary(
                    deviations, times, tolerances.get("plane_m"), "plane_m"
                )
            elif kind in ("path", "reference_path", "эталонный_путь"):
                ref_points = reference.get("points")
                if ref_points is None:
                    raise GeometryError("INVALID_REFERENCE", "Для эталонного пути нужны points")
                deviations = deviation_from_reference(points, ref_points)
                result["reference_path"] = _violation_summary(
                    deviations, times, tolerances.get("reference_path_m"), "reference_path_m"
                )
            else:
                result["reference_path"] = {
                    "available": False,
                    "reason": f"неизвестный тип эталона '{kind}'",
                }
        elif tolerances.get("line_m") is not None:
            result["line"] = {
                "available": False,
                "reason": "без эталонной линии вывод об отклонении отсутствует",
            }
        elif tolerances.get("plane_m") is not None:
            result["plane"] = {
                "available": False,
                "reason": "без эталонной плоскости вывод об отклонении отсутствует",
            }
    else:
        if tolerances.get("line_m") is not None:
            result["line"] = {"available": False, "reason": "без эталона или точек вывод отсутствует"}
        if tolerances.get("plane_m") is not None:
            result["plane"] = {"available": False, "reason": "без эталона или точек вывод отсутствует"}
    if feed_rate is not None or target_feed_rate is not None:
        if feed_rate is not None and target_feed_rate is not None:
            rates = np.asarray(feed_rate, dtype=float)
            target_rate = float(target_feed_rate)
            if not math.isfinite(target_rate) or target_rate <= 0.0:
                raise GeometryError("INVALID_FEED_RATE", "Заданная подача должна быть положительной")
            deviations = np.abs(rates - target_rate)
            tolerance = tolerances.get("feed_rate")
            summary = _violation_summary(deviations, times, tolerance, "feed_rate")
            summary["target_feed_rate"] = target_rate
            result["feed_rate"] = summary
        else:
            result["feed_rate"] = {
                "available": False,
                "reason": "без заданной подачи и измерений вывод отсутствует",
            }
    # Итоговое технологическое соответствие по доступным проверкам.
    checks = [
        block.get("conforms")
        for key, block in result.items()
        if key not in ("available", "units") and isinstance(block, dict) and block.get("available") and block.get("conforms") is not None
    ]
    result["operation_conforms"] = bool(all(checks)) if checks else None
    result["conformance_reason"] = (
        "проверки допусков выполнены"
        if checks
        else "активных проверок с допусками нет"
    )
    violations = []
    for key, block in result.items():
        if key in ("available", "units", "operation_conforms", "conformance_reason"):
            continue
        if isinstance(block, dict) and block.get("available") and block.get("conforms") is False:
            violations.append(
                {
                    "kind": key,
                    "point": block.get("violation_point"),
                    "magnitude": block.get("violation_magnitude"),
                    "tolerance": block.get("tolerance"),
                }
            )
    result["violations"] = violations
    return result


def evaluate_geometry_batch(
    points: list[dict],
    *,
    snapshot: Optional[dict] = None,
    evaluator: Optional[Callable[[list[dict], dict], list[dict]]] = None,
    chunk_size: int = 128,
    frame_id: str = "world",
) -> dict:
    """Пакетно вычисляет FK, Якобиан и расстояния на локальной копии снимка.

    Результат обязан совпадать при разбиении точек на блоки. Живая сцена и
    переданный снимок не изменяются; оценивающий вызов получает глубокую копию.
    """
    if evaluator is None:
        raise GeometryError(
            "EVALUATOR_UNAVAILABLE",
            "Не передан локальный вычислитель FK/Якобиана/расстояний; требуется нативный пакетный вызов",
        )
    size = max(1, int(chunk_size))
    snapshot_copy = copy.deepcopy(snapshot or {})
    before_hash = __import__("hashlib").sha256(
        __import__("json").dumps(snapshot_copy, ensure_ascii=False, sort_keys=True, default=str).encode("utf-8")
    ).hexdigest()
    combined: list[dict] = []
    for start in range(0, len(points), size):
        chunk = copy.deepcopy(points[start:start + size])
        local_snapshot = copy.deepcopy(snapshot_copy)
        output = evaluator(chunk, local_snapshot)
        if not isinstance(output, list) or len(output) != len(chunk):
            raise GeometryError(
                "BATCH_RESULT_MISMATCH",
                "Пакетный вычислитель вернул неверное число результатов",
            )
        combined.extend(output)
    after_hash = __import__("hashlib").sha256(
        __import__("json").dumps(snapshot, ensure_ascii=False, sort_keys=True, default=str).encode("utf-8")
    ).hexdigest() if snapshot is not None else before_hash
    if snapshot is not None and after_hash != before_hash:
        raise GeometryError("SNAPSHOT_MUTATED", "Пакетный вычислитель изменил исходный снимок")
    return {
        "frame_id": str(frame_id),
        "point_count": len(combined),
        "chunk_size": size,
        "evaluations": combined,
        "visually_unchanged_scene": True,
        "local_snapshot": True,
        "snapshot_checksum": before_hash,
    }


__all__ = [
    "DEFAULT_THRESHOLDS",
    "GeometryError",
    "quaternion_rotation_angle",
    "quaternion_from_rpy",
    "tcp_metrics",
    "jacobian_singularities",
    "compare_singularity_metrics",
    "clearance_metrics",
    "deviation_from_line",
    "deviation_from_plane",
    "deviation_from_reference",
    "accuracy_metrics",
    "evaluate_geometry_batch",
    "normalize_time_grid",
    "angular_acceleration_metrics",
    "linear_jerk_metrics",
    "elbow_deviation_metrics",
    "max_clearance_metrics",
    "compute_motion_metrics",
    "weighted_derivative_summary",
]

normalize_time_grid = motion.normalize_time_grid
angular_acceleration_metrics = motion.angular_acceleration_metrics
linear_jerk_metrics = motion.linear_jerk_metrics
elbow_deviation_metrics = motion.elbow_deviation_metrics
max_clearance_metrics = motion.max_clearance_metrics
compute_motion_metrics = motion.compute_motion_metrics
