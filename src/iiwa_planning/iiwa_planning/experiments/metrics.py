"""Суставные, интервальные и сводные кинематические показатели.

Реализация следует определениям спецификации: геометрия по положениям,
производные по фактической временной сетке, интегралы трапециями, рывок
постоянен на каждом интервале и взвешен его длительностью. Отсутствующие
временные метки или производные не заменяются нулями.
"""

from __future__ import annotations

import copy
import math
from typing import Any, Iterable, Optional

import numpy as np


JOINT_NAMES = tuple(f"joint{i}" for i in range(1, 8))
METRIC_KEYS = (
    "planning_time_s",
    "length_rad",
    "duration_s",
    "peak_velocity_rad_s",
    "peak_acceleration_rad_s2",
    "peak_jerk_rad_s3",
    "min_clearance_m",
)
UNITS = {
    "position": "рад",
    "time": "с",
    "velocity": "рад/с",
    "acceleration": "рад/с^2",
    "jerk": "рад/с^3",
    "length": "рад",
    "integral_velocity": "рад²/с",
    "integral_acceleration": "рад²/с³",
    "integral_jerk": "рад²/с⁵",
    "clearance": "м",
}
KINEMATIC_NOTE = (
    "I_v, I_a и I_j — кинематические интегралы квадратов скоростей, ускорений "
    "и рывка; это не энергия, не расход электричества и не работа."
)


def _time_value(point: Any) -> Optional[float]:
    """Извлекает время точки в секундах из поддерживаемых представлений."""
    if isinstance(point, dict):
        for key in ("time_from_start", "time", "t", "timestamp", "time_s"):
            if key in point and point[key] is not None:
                return _parse_time(point[key])
        stamp = point.get("stamp")
        if isinstance(stamp, dict):
            return _parse_time(stamp)
    for key in ("time_from_start", "time", "t", "timestamp"):
        if hasattr(point, key):
            value = getattr(point, key)
            if value is not None:
                return _parse_time(value)
    stamp = getattr(point, "stamp", None)
    if stamp is not None:
        return _parse_time(stamp)
    return None


def _parse_time(value: Any) -> Optional[float]:
    """Преобразует секунды, Duration или словарь sec/nanosec в секунды."""
    if isinstance(value, dict):
        if "sec" in value or "nanosec" in value:
            return float(value.get("sec", 0)) + float(value.get("nanosec", 0)) * 1e-9
        if "seconds" in value or "nanoseconds" in value:
            return float(value.get("seconds", 0)) + float(value.get("nanoseconds", 0)) * 1e-9
        return None
    if hasattr(value, "sec") and hasattr(value, "nanosec"):
        return float(value.sec) + float(value.nanosec) * 1e-9
    if hasattr(value, "seconds") and hasattr(value, "nanoseconds"):
        return float(value.seconds) + float(value.nanoseconds) * 1e-9
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        number = float(value)
        return number if math.isfinite(number) else None
    return None


def _vector_value(point: Any, names: tuple[str, ...]) -> Optional[list[float]]:
    """Извлекает вектор из семи суставов из словаря или объекта."""
    raw = None
    if isinstance(point, dict):
        for name in names:
            if name in point and point[name] is not None:
                raw = point[name]
                break
    else:
        for name in names:
            if hasattr(point, name):
                value = getattr(point, name)
                if value is not None:
                    raw = value
                    break
    if raw is None:
        return None
    try:
        values = [float(item) for item in raw]
    except Exception:
        return None
    if len(values) != 7 or any(not math.isfinite(item) for item in values):
        return None
    return values


def normalize_points(points: Any) -> dict:
    """Разбирает список точек или готовый словарь рядов в канонические массивы."""
    if isinstance(points, dict) and "positions" in points and isinstance(points["positions"], list) and (not points["positions"] or isinstance(points["positions"][0], list)):
        times_raw = points.get("times", points.get("time"))
        positions_raw = points.get("positions", [])
        velocities_raw = points.get("velocities")
        accelerations_raw = points.get("accelerations")
        jerks_raw = points.get("jerks")
    else:
        items = list(points or [])
        times_raw = []
        positions_raw = []
        velocities_list = []
        accelerations_list = []
        jerks_list = []
        any_v = False
        any_a = False
        any_j = False
        for point in items:
            times_raw.append(_time_value(point))
            positions_raw.append(_vector_value(point, ("positions", "position", "q")))
            velocity = _vector_value(point, ("velocities", "velocity", "v"))
            acceleration = _vector_value(point, ("accelerations", "acceleration", "a"))
            jerk = _vector_value(point, ("jerks", "jerk", "j"))
            any_v = any_v or velocity is not None
            any_a = any_a or acceleration is not None
            any_j = any_j or jerk is not None
            velocities_list.append(velocity)
            accelerations_list.append(acceleration)
            jerks_list.append(jerk)
        velocities_raw = velocities_list if any_v else None
        accelerations_raw = accelerations_list if any_a else None
        jerks_raw = jerks_list if any_j else None
    positions: list[list[float]] = []
    for row in positions_raw or []:
        values = [float(value) for value in row]
        if len(values) != 7 or any(not math.isfinite(v) for v in values):
            raise ValueError("Положения точек должны содержать семь конечных чисел")
        positions.append(values)
    times: list[Optional[float]] = []
    if times_raw is None:
        times = [None] * len(positions)
    else:
        for value in times_raw:
            times.append(_parse_time(value) if not isinstance(value, (int, float)) else float(value))
    if times_raw is None and isinstance(points, dict) and "times" not in points:
        times = [None] * len(positions)

    def rows_or_none(raw, name: str):
        if raw is None:
            return None
        if isinstance(raw, dict) and "per_joint" in raw:
            raw = raw["per_joint"]
        result = []
        for row in raw:
            if row is None:
                return None
            try:
                values = [float(value) for value in row]
            except Exception:
                return None
            if len(values) != 7 or any(not math.isfinite(v) for v in values):
                return None
            result.append(values)
        if len(result) != len(positions):
            raise ValueError(f"Число строк {name} не совпадает с числом точек")
        return result

    return {
        "times": times,
        "positions": positions,
        "velocities": rows_or_none(velocities_raw, "velocities"),
        "accelerations": rows_or_none(accelerations_raw, "accelerations"),
        "jerks": rows_or_none(jerks_raw, "jerks"),
    }


def _valid_time_grid(times: list[Optional[float]]) -> tuple[bool, list[float], str]:
    """Проверяет возрастание временной сетки; одинаковые метки отключают время."""
    if len(times) < 2 or any(value is None or not math.isfinite(float(value)) for value in times):
        return False, [], "временные метки отсутствуют или нечисловы"
    values = [float(value) for value in times]
    for index in range(1, len(values)):
        if values[index] == values[index - 1]:
            return False, [], "временные метки одинаковы: временные оценки недоступны"
        if values[index] < values[index - 1]:
            return False, [], "временные метки убывают: временная шкала недействительна"
    return True, values, ""


def _trapezoid_weights(times: list[float]) -> list[float]:
    """Веса трапеций по фактической неравномерной сетке."""
    n = len(times)
    weights = [0.0] * n
    if n < 2:
        return weights
    for index in range(n - 1):
        dt = times[index + 1] - times[index]
        weights[index] += 0.5 * dt
        weights[index + 1] += 0.5 * dt
    return weights


def _interval_values(times: list[float], rows: list[list[float]]) -> tuple[list[list[float]], list[float]]:
    """Постоянные производные на интервалах и их длительности."""
    interval_rows: list[list[float]] = []
    weights: list[float] = []
    for index in range(len(times) - 1):
        dt = times[index + 1] - times[index]
        if dt <= 0.0:
            continue
        interval_rows.append(
            [(rows[index + 1][j] - rows[index][j]) / dt for j in range(7)]
        )
        weights.append(dt)
    return interval_rows, weights


def _series_stats(
    joint_rows: list[list[float]],
    times: list[float],
    *,
    has_time: bool,
    deadzone: float,
    near_zero: float,
    limits_physical: Optional[dict] = None,
    limits_configured: Optional[dict] = None,
    limit_key: Optional[str] = None,
) -> dict:
    """Статистика точечного ряда по семи суставам и глобально."""
    n = len(joint_rows)
    if n == 0:
        return {
            "available": False,
            "reason": "ряд отсутствует",
            "per_joint": [],
        }
    per_joint = []
    weights = _trapezoid_weights(times) if has_time and len(times) == n else None
    duration = float(times[-1] - times[0]) if has_time and len(times) == n and n > 1 else None
    global_peak = 0.0
    global_peak_joint = None
    global_peak_time = None
    global_min = None
    global_max = None
    global_max_abs = 0.0
    global_mean_abs_weighted = 0.0
    global_sq_integral = 0.0
    global_sum_abs_integral = 0.0
    for joint_index, name in enumerate(JOINT_NAMES):
        values = [row[joint_index] for row in joint_rows]
        abs_values = [abs(value) for value in values]
        peak_index = max(range(n), key=lambda idx: abs_values[idx])
        peak = abs_values[peak_index]
        min_value = min(values)
        max_value = max(values)
        near_zero_count = sum(1 for value in values if abs(value) <= near_zero)
        # Смены знака с документированной зоной нечувствительности.
        signs = []
        for value in values:
            if abs(value) <= deadzone:
                continue
            signs.append(1 if value > 0 else -1)
        sign_changes = sum(1 for i in range(1, len(signs)) if signs[i] != signs[i - 1])
        abs_integral = None
        sq_integral = None
        time_integral = None
        near_zero_time_fraction = None
        mean_abs = sum(abs_values) / n
        rms = math.sqrt(sum(value * value for value in values) / n)
        if weights is not None:
            abs_integral = sum(weights[i] * abs_values[i] for i in range(n))
            sq_integral = sum(weights[i] * values[i] * values[i] for i in range(n))
            time_integral = duration
            if duration and duration > 0.0:
                near_zero_time_fraction = sum(
                    weights[i] for i in range(n) if abs_values[i] <= near_zero
                ) / duration
                mean_abs = abs_integral / duration
                rms = math.sqrt(sq_integral / duration)
            near_zero_interval_fraction = near_zero_count / n
        else:
            near_zero_interval_fraction = near_zero_count / n
        physical_limit = None
        configured_limit = None
        if limit_key:
            physical_limit = _limit_for_joint(limits_physical, limit_key, joint_index)
            configured_limit = _limit_for_joint(limits_configured, limit_key, joint_index)
        usage_physical = {
            "peak": _safe_ratio(peak, physical_limit),
            "rms": _safe_ratio(rms, physical_limit),
        }
        usage_configured = {
            "peak": _safe_ratio(peak, configured_limit),
            "rms": _safe_ratio(rms, configured_limit),
        }
        entry = {
            "joint": name,
            "minimum": min_value,
            "maximum": max_value,
            "range": max_value - min_value,
            "peak_abs": peak,
            "peak_time_s": times[peak_index] if has_time and len(times) == n else None,
            "peak_zero_based_index": peak_index,
            "mean_abs": mean_abs,
            "rms": rms,
            "integral_abs": _finite_or_none(abs_integral),
            "integral_square": _finite_or_none(sq_integral),
            "sign_changes": sign_changes,
            "near_zero_count": near_zero_count,
            "near_zero_point_fraction": near_zero_interval_fraction,
            "near_zero_time_fraction": _finite_or_none(near_zero_time_fraction),
            "limit_physical": physical_limit,
            "limit_configured": configured_limit,
            "usage_physical": usage_physical,
            "usage_configured": usage_configured,
        }
        per_joint.append(entry)
        if global_peak_joint is None or peak > global_peak:
            global_peak = peak
            global_peak_joint = name
            global_peak_time = entry["peak_time_s"]
        if global_min is None or min_value < global_min:
            global_min = min_value
        if global_max is None or max_value > global_max:
            global_max = max_value
        global_max_abs = max(global_max_abs, peak)
        if weights is not None:
            global_mean_abs_weighted += abs_integral
            global_sq_integral += sq_integral
            global_sum_abs_integral += abs_integral
        else:
            global_mean_abs_weighted += mean_abs
    global_entry = {
        "peak_abs": global_peak,
        "peak_joint": global_peak_joint,
        "peak_time_s": global_peak_time,
        "minimum": global_min,
        "maximum": global_max,
        "mean_abs": (
            global_mean_abs_weighted / duration
            if has_time and weights is not None and duration
            else (global_mean_abs_weighted / 7.0 if n else None)
        ),
        "rms_all_joints": (
            math.sqrt(global_sq_integral / (7.0 * duration))
            if has_time and weights is not None and duration and duration > 0.0
            else None
        ),
        "integral_sum_abs": _finite_or_none(global_sum_abs_integral if weights is not None else None),
        "integral_sum_square": _finite_or_none(global_sq_integral if weights is not None else None),
    }
    max_joint_usage_phys = None
    max_joint_usage_conf = None
    for entry in per_joint:
        for key in ("peak",):
            value = entry["usage_physical"].get(key)
            if value is not None and (max_joint_usage_phys is None or value > max_joint_usage_phys):
                max_joint_usage_phys = value
            value = entry["usage_configured"].get(key)
            if value is not None and (max_joint_usage_conf is None or value > max_joint_usage_conf):
                max_joint_usage_conf = value
    global_entry["peak_usage_physical"] = max_joint_usage_phys
    global_entry["peak_usage_configured"] = max_joint_usage_conf
    return {
        "available": True,
        "kind": "point",
        "per_joint": per_joint,
        "global": global_entry,
    }


def _finite_or_none(value: Any) -> Optional[float]:
    if value is None:
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def _safe_ratio(value: float, limit: Optional[float]) -> Optional[float]:
    if limit is None or not math.isfinite(float(limit)) or float(limit) <= 0.0:
        return None
    return float(value) / float(limit)


def _limit_for_joint(limits: Optional[dict], key: str, joint_index: int) -> Optional[float]:
    if not limits:
        return None
    value = limits.get(key)
    if value is None:
        return None
    try:
        if isinstance(value, (list, tuple)):
            result = float(value[joint_index])
        else:
            result = float(value)
    except Exception:
        return None
    if not math.isfinite(result):
        return None
    return result


def _normalize_limits(limits: Optional[dict]) -> tuple[dict, dict]:
    """Разделяет физические и заданные лимиты; плоский словарь считается обоими."""
    if not limits:
        return {}, {}
    physical = limits.get("physical") if isinstance(limits.get("physical"), dict) else None
    configured = limits.get("configured") if isinstance(limits.get("configured"), dict) else None
    if physical is None and configured is None:
        base = {k: v for k, v in limits.items() if k not in ("physical", "configured")}
        return copy.deepcopy(base), copy.deepcopy(base)
    return copy.deepcopy(physical or {}), copy.deepcopy(configured or physical or {})


def _positions_geometry(positions: list[list[float]], limits_phys: dict, limits_conf: dict) -> dict:
    """Геометрические показатели по суставам без привлечения времени."""
    n = len(positions)
    if n == 0:
        return {"available": False, "reason": "нет точек", "per_joint": []}
    path_length = 0.0
    per_joint = []
    for joint_index, name in enumerate(JOINT_NAMES):
        values = [row[joint_index] for row in positions]
        travel = sum(abs(values[i + 1] - values[i]) for i in range(n - 1))
        max_step = max((abs(values[i + 1] - values[i]) for i in range(n - 1)), default=0.0)
        min_value = min(values)
        max_value = max(values)
        lower_phys = _limit_for_joint(limits_phys, "min_position", joint_index)
        upper_phys = _limit_for_joint(limits_phys, "max_position", joint_index)
        lower_conf = _limit_for_joint(limits_conf, "min_position", joint_index)
        upper_conf = _limit_for_joint(limits_conf, "max_position", joint_index)
        entry = {
            "joint": name,
            "initial": values[0],
            "final": values[-1],
            "minimum": min_value,
            "maximum": max_value,
            "range": max_value - min_value,
            "max_step": max_step,
            "travel": travel,
            "final_error": abs(values[-1] - values[0]),
            "margin_physical": {
                "lower": (min_value - lower_phys) if lower_phys is not None else None,
                "upper": (upper_phys - max_value) if upper_phys is not None else None,
            },
            "margin_configured": {
                "lower": (min_value - lower_conf) if lower_conf is not None else None,
                "upper": (upper_conf - max_value) if upper_conf is not None else None,
            },
        }
        per_joint.append(entry)
    for index in range(n - 1):
        delta = [positions[index + 1][j] - positions[index][j] for j in range(7)]
        path_length += math.sqrt(sum(value * value for value in delta))
    direct_vector = [positions[-1][j] - positions[0][j] for j in range(7)]
    direct_distance = math.sqrt(sum(value * value for value in direct_vector))
    return {
        "available": True,
        "length_rad": path_length,
        "direct_distance_rad": direct_distance,
        "direct_to_length": (direct_distance / path_length) if path_length > 0.0 else None,
        "direct_to_length_reason": "" if path_length > 0.0 else "нулевой путь: отношение D/L отсутствует",
        "total_joint_travel": sum(item["travel"] for item in per_joint),
        "per_joint": per_joint,
        "units": {"length_rad": "рад", "direct_distance_rad": "рад"},
    }


def joint_metrics(points: Any, limits: Optional[dict] = None, settings: Optional[dict] = None) -> dict:
    """Вычисляет суставные показатели, интегралы и семь старых метрик.

    ``points`` принимает список словарей/объектов с time_from_start,
    positions, velocities и accelerations либо словарь рядов. Если временные
    метки одинаковы или отсутствуют, геометрия сохраняется, а временные
    показатели получают причину недоступности вместо нулей.
    """
    settings = dict(settings or {})
    normalized = normalize_points(points)
    positions = normalized["positions"]
    times = normalized["times"]
    has_time, time_values, time_reason = _valid_time_grid(times)
    if has_time and any(t <= 0.0 for t in [time_values[0]]):
        # Начальное время может быть отрицательным в общей шкале; длительность
        # считается по разности, важна только монотонность.
        pass
    deadzone = float(settings.get("sign_change_deadzone", 1e-9))
    near_zero = float(settings.get("near_zero_threshold", 1e-9))
    physical_limits, configured_limits = _normalize_limits(limits)
    geometry = _positions_geometry(positions, physical_limits, configured_limits)
    duration = (time_values[-1] - time_values[0]) if has_time else None
    result: dict = {
        "schema_version": "1",
        "metric_version": str(settings.get("metric_version", "1")),
        "units": dict(UNITS),
        "method": {
            "time": "фактическая временная сетка точек",
            "integration": "трапеции по фактическому времени",
            "jerk": "j_k=(a_(k+1)-a_k)/dt_k, постоянно на интервале, вес dt_k",
            "quantiles": "линейные квантили (n-1)p (в статистике)",
            "derivatives": settings.get("derivative_method", "заданные производные либо конечные разности"),
            "sign_change_deadzone": deadzone,
            "near_zero_threshold": near_zero,
        },
        "kinematic_note": KINEMATIC_NOTE,
        "has_time": bool(has_time),
        "time_reason": time_reason,
        "duration_s": _finite_or_none(duration),
        "time_start_s": time_values[0] if has_time else None,
        "time_end_s": time_values[-1] if has_time else None,
        "point_count": len(positions),
        "geometry": geometry,
        "length_rad": geometry.get("length_rad"),
        "direct_distance_rad": geometry.get("direct_distance_rad"),
        "direct_to_length": geometry.get("direct_to_length"),
    }
    velocity_rows = normalized["velocities"]
    acceleration_rows = normalized["accelerations"]
    jerk_rows = normalized["jerks"]
    # Точечные скорости.
    if velocity_rows is not None:
        velocity_stats = _series_stats(
            velocity_rows, time_values if has_time else [],
            has_time=has_time,
            deadzone=deadzone,
            near_zero=near_zero,
            limits_physical=physical_limits,
            limits_configured=configured_limits,
            limit_key="max_velocity",
        )
        velocity_stats["source"] = "points"
        result["velocities"] = velocity_stats
    else:
        result["velocities"] = {
            "available": False,
            "reason": "скорости не заданы; производные по положениям не подменяются нулями",
        }
    # Точечные ускорения.
    if acceleration_rows is not None:
        acceleration_stats = _series_stats(
            acceleration_rows, time_values if has_time else [],
            has_time=has_time,
            deadzone=deadzone,
            near_zero=near_zero,
            limits_physical=physical_limits,
            limits_configured=configured_limits,
            limit_key="max_acceleration",
        )
        acceleration_stats["source"] = "points"
        result["accelerations"] = acceleration_stats
    else:
        result["accelerations"] = {
            "available": False,
            "reason": "ускорения не заданы; производные по скоростям не подменяются нулями",
        }
    # Интервальный рывок по ускорениям (основное определение спецификации).
    jerk_interval: dict = {"available": False, "reason": "рывок недоступен"}
    if has_time and acceleration_rows is not None and len(time_values) >= 2:
        interval_rows, interval_weights = _interval_values(time_values, acceleration_rows)
        if interval_rows and len(interval_rows) == len(interval_weights):
            # Для интервальных значений знак/минимум считаем по значениям,
            # интегралы — взвешенно по dt_k; время пика — начало интервала.
            per_joint = []
            integral_sum = 0.0
            peak_global = 0.0
            peak_joint = None
            peak_time = None
            near_zero_interval_time = 0.0
            total_interval_time = sum(interval_weights)
            for joint_index, name in enumerate(JOINT_NAMES):
                values = [row[joint_index] for row in interval_rows]
                abs_values = [abs(v) for v in values]
                peak_idx = max(range(len(values)), key=lambda i: abs_values[i])
                peak = abs_values[peak_idx]
                peak_time_joint = time_values[peak_idx]
                signs = []
                for value in values:
                    if abs(value) <= deadzone:
                        continue
                    signs.append(1 if value > 0 else -1)
                sign_changes = sum(1 for i in range(1, len(signs)) if signs[i] != signs[i - 1])
                integral_abs = sum(interval_weights[i] * abs_values[i] for i in range(len(values)))
                integral_sq = sum(interval_weights[i] * values[i] * values[i] for i in range(len(values)))
                mean_abs = integral_abs / total_interval_time if total_interval_time > 0 else None
                rms = math.sqrt(integral_sq / total_interval_time) if total_interval_time > 0 else None
                limit_phys = _limit_for_joint(physical_limits, "max_jerk", joint_index)
                limit_conf = _limit_for_joint(configured_limits, "max_jerk", joint_index)
                near_zero_weight = sum(
                    interval_weights[i] for i in range(len(values)) if abs_values[i] <= near_zero
                )
                near_zero_interval_time += near_zero_weight
                entry = {
                    "joint": name,
                    "minimum": min(values),
                    "maximum": max(values),
                    "peak_abs": peak,
                    "peak_time_s": peak_time_joint,
                    "mean_abs": mean_abs,
                    "rms": rms,
                    "integral_abs": integral_abs,
                    "integral_square": integral_sq,
                    "sign_changes": sign_changes,
                    "near_zero_time_fraction": (
                        near_zero_weight / total_interval_time if total_interval_time > 0 else None
                    ),
                    "limit_physical": limit_phys,
                    "limit_configured": limit_conf,
                    "usage_physical": {
                        "peak": _safe_ratio(peak, limit_phys),
                        "rms": _safe_ratio(rms, limit_phys),
                    },
                    "usage_configured": {
                        "peak": _safe_ratio(peak, limit_conf),
                        "rms": _safe_ratio(rms, limit_conf),
                    },
                }
                per_joint.append(entry)
                integral_sum += integral_sq
                if peak_joint is None or peak > peak_global:
                    peak_global = peak
                    peak_joint = name
                    peak_time = peak_time_joint
            jerk_interval = {
                "available": True,
                "kind": "interval",
                "method": "j_k=(a_(k+1)-a_k)/dt_k, постоянное значение на интервале",
                "interval_count": len(interval_rows),
                "per_joint": per_joint,
                "global": {
                    "peak_abs": peak_global,
                    "peak_joint": peak_joint,
                    "peak_time_s": peak_time,
                    "integral_sum_square": integral_sum,
                    "near_zero_time_fraction": (
                        near_zero_interval_time / (7.0 * total_interval_time)
                        if total_interval_time > 0 else None
                    ),
                },
                "integral_jerk": integral_sum,
            }
    elif jerk_rows is not None:
        jerk_stats = _series_stats(
            jerk_rows, time_values if has_time else [],
            has_time=has_time,
            deadzone=deadzone,
            near_zero=near_zero,
            limits_physical=physical_limits,
            limits_configured=configured_limits,
            limit_key="max_jerk",
        )
        jerk_stats["source"] = "points"
        result["jerks"] = jerk_stats
    if jerk_interval.get("available"):
        result["jerks"] = jerk_interval
        result["jerk_intervals"] = jerk_interval
    else:
        result["jerks"] = jerk_interval if jerk_rows is None else result.get("jerks", jerk_interval)
    # Интегралы по фактической сетке, только если времена валидны.
    integrals: dict = {
        "method": "трапеции по фактическому времени" if has_time else "недоступны без временной шкалы",
        "I_v": None,
        "I_a": None,
        "I_j": None,
        "units": {
            "I_v": "рад²/с",
            "I_a": "рад²/с³",
            "I_j": "рад²/с⁵",
        },
    }
    if has_time and len(time_values) >= 2:
        weights = _trapezoid_weights(time_values)
        if velocity_rows is not None:
            i_v = sum(
                weights[i] * sum(velocity_rows[i][j] ** 2 for j in range(7))
                for i in range(len(time_values))
            )
            integrals["I_v"] = float(i_v)
            integrals["I_v_per_s"] = float(i_v / duration) if duration and duration > 0 else None
            integrals["I_v_per_rad"] = (
                float(i_v / geometry["length_rad"])
                if geometry.get("length_rad") and geometry["length_rad"] > 0 else None
            )
        if acceleration_rows is not None:
            i_a = sum(
                weights[i] * sum(acceleration_rows[i][j] ** 2 for j in range(7))
                for i in range(len(time_values))
            )
            integrals["I_a"] = float(i_a)
            integrals["I_a_per_s"] = float(i_a / duration) if duration and duration > 0 else None
            integrals["I_a_per_rad"] = (
                float(i_a / geometry["length_rad"])
                if geometry.get("length_rad") and geometry["length_rad"] > 0 else None
            )
            if jerk_interval.get("available"):
                i_j = float(jerk_interval["global"]["integral_sum_square"])
                integrals["I_j"] = i_j
                integrals["I_j_per_s"] = float(i_j / duration) if duration and duration > 0 else None
                integrals["I_j_per_rad"] = (
                    float(i_j / geometry["length_rad"])
                    if geometry.get("length_rad") and geometry["length_rad"] > 0 else None
                )
            elif jerk_rows is not None:
                # Явные точечные рывки интегрируются трапециями.
                i_j = sum(
                    weights[i] * sum(jerk_rows[i][j] ** 2 for j in range(7))
                    for i in range(len(time_values))
                )
                integrals["I_j"] = float(i_j)
        result["integrals"] = integrals
    else:
        result["integrals"] = integrals

    # Семь совместимых показателей старого экспорта.
    old_metrics = {
        "planning_time_s": _finite_or_none(settings.get("planning_time_s")),
        "length_rad": _finite_or_none(geometry.get("length_rad")),
        "duration_s": _finite_or_none(duration),
        "peak_velocity_rad_s": None,
        "peak_acceleration_rad_s2": None,
        "peak_jerk_rad_s3": None,
        "min_clearance_m": _finite_or_none(settings.get("min_clearance_m", settings.get("clearance_m"))),
    }
    if velocity_rows is not None:
        old_metrics["peak_velocity_rad_s"] = max(
            (abs(value) for row in velocity_rows for value in row), default=0.0
        )
    if acceleration_rows is not None:
        old_metrics["peak_acceleration_rad_s2"] = max(
            (abs(value) for row in acceleration_rows for value in row), default=0.0
        )
    if jerk_interval.get("available"):
        old_metrics["peak_jerk_rad_s3"] = jerk_interval["global"]["peak_abs"]
    elif jerk_rows is not None:
        old_metrics["peak_jerk_rad_s3"] = max(
            (abs(value) for row in jerk_rows for value in row), default=0.0
        )
    elif has_time and acceleration_rows is not None:
        # Совместимость с planning_benchmarks: рывок по соседним ускорениям.
        peak = 0.0
        for index in range(len(time_values) - 1):
            dt = time_values[index + 1] - time_values[index]
            if dt <= 0:
                continue
            for j in range(7):
                peak = max(peak, abs(acceleration_rows[index + 1][j] - acceleration_rows[index][j]) / dt)
        old_metrics["peak_jerk_rad_s3"] = peak
    result["old_metrics"] = old_metrics
    result["missing_metrics"] = [key for key in METRIC_KEYS if old_metrics.get(key) is None]
    return result


__all__ = [
    "JOINT_NAMES",
    "METRIC_KEYS",
    "UNITS",
    "KINEMATIC_NOTE",
    "normalize_points",
    "joint_metrics",
]
