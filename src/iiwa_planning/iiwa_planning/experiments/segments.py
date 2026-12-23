"""Именованные и пользовательские участки траектории.

Участки задаются индексами, временем или событиями и принадлежат версии
обработки траектории. После повторной параметризации TOTG границы переносятся
по событиям либо согласованным положениям на пути; неоднозначная граница
помечается недоступной, но полная траектория остаётся доступной.
"""

from __future__ import annotations

import copy
import math
from typing import Any, Iterable, Optional

import numpy as np

from .contracts import ExperimentError
from .metrics import normalize_points


def _points_from_trajectory(trajectory: Any) -> dict:
    """Приводит траекторию к каноническим массивам времени и положений."""
    if isinstance(trajectory, dict) and "points" in trajectory and isinstance(trajectory["points"], list):
        return normalize_points(trajectory["points"])
    return normalize_points(trajectory)


def _time_at(points: dict, index: int) -> float:
    times = points["times"]
    if index < 0 or index >= len(times):
        raise ExperimentError("SEGMENT_INDEX_OUT_OF_RANGE", f"Индекс точки {index} выходит за границы траектории", "segments")
    value = times[index]
    if value is None or not math.isfinite(float(value)):
        # Для геометрических участков без времени используем индекс как позицию.
        return float(index)
    return float(value)


def _event_lookup(events: Any) -> dict:
    """Нормализует события траектории: имя → индекс или время."""
    if events is None:
        return {}
    if isinstance(events, dict):
        return {str(k): v for k, v in events.items()}
    if isinstance(events, (list, tuple)):
        result = {}
        for item in events:
            if isinstance(item, dict):
                name = str(item.get("name") or item.get("id") or "")
                if name:
                    result[name] = item.get("index", item.get("time", item.get("time_s")))
        return result
    return {}


def _resolve_event(events: dict, name: Any, points: dict, field_name: str) -> dict:
    """Разрешает событие в индекс и время."""
    event_name = str(name or "").strip()
    if not event_name:
        raise ExperimentError("SEGMENT_EVENT_INVALID", f"Пустое имя события в поле {field_name}", field_name)
    if event_name not in events:
        raise ExperimentError("SEGMENT_EVENT_NOT_FOUND", f"Событие '{event_name}' отсутствует на траектории", field_name)
    raw = events[event_name]
    index = None
    time_value = None
    if isinstance(raw, dict):
        index = raw.get("index", raw.get("point_index"))
        time_value = raw.get("time", raw.get("time_s"))
    elif isinstance(raw, (int, np.integer)) and not isinstance(raw, bool):
        index = int(raw)
    else:
        time_value = raw
    if index is None and time_value is not None:
        target_time = float(time_value)
        times = points["times"]
        # Точное совпадение времени либо ближайшая точка.
        for candidate_index, candidate in enumerate(times):
            if candidate is not None and abs(float(candidate) - target_time) <= 1e-9:
                index = candidate_index
                break
        if index is None:
            raise ExperimentError(
                "SEGMENT_EVENT_UNRESOLVED",
                f"Событие '{event_name}' задано временем {target_time}, которого нет на сетке",
                field_name,
            )
    if index is None:
        raise ExperimentError("SEGMENT_EVENT_UNRESOLVED", f"Событие '{event_name}' не содержит индекса или времени", field_name)
    index = int(index)
    if index < 0 or index >= len(points["positions"]):
        raise ExperimentError("SEGMENT_INDEX_OUT_OF_RANGE", f"Событие '{event_name}' указывает индекс {index} за границами траектории", field_name)
    time_value = _time_at(points, index)
    return {"event": event_name, "index": index, "time_s": time_value}


def validate_segments(
    segments: Iterable[dict],
    trajectory: Any,
    *,
    trajectory_version: Optional[str] = None,
    events: Optional[Any] = None,
) -> list[dict]:
    """Проверяет участки и возвращает их с разрешёнными индексами и временем."""
    points = _points_from_trajectory(trajectory)
    count = len(points["positions"])
    if count < 2:
        raise ExperimentError("INVALID_TRAJECTORY", "Для разметки участков нужна траектория минимум из двух точек")
    event_map = _event_lookup(events if events is not None else (trajectory.get("events") if isinstance(trajectory, dict) else None))
    raw_segments = list(segments or [])
    names = set()
    result = []
    for index, item in enumerate(raw_segments):
        if not isinstance(item, dict):
            raise ExperimentError("INVALID_SEGMENT", f"Участок {index} должен быть объектом", f"segments[{index}]")
        name = str(item.get("name") or item.get("segment_name") or "").strip()
        if not name:
            raise ExperimentError("INVALID_SEGMENT", f"У участка {index} отсутствует имя", f"segments[{index}].name")
        if name in names:
            raise ExperimentError("DUPLICATE_SEGMENT", f"Имя участка '{name}' повторяется", f"segments[{index}].name")
        names.add(name)
        version = item.get("trajectory_version", item.get("version"))
        if version is not None and trajectory_version is not None and str(version) != str(trajectory_version):
            raise ExperimentError(
                "SEGMENT_VERSION_MISMATCH",
                f"Участок '{name}' принадлежит версии траектории '{version}', а проверяется версия '{trajectory_version}'",
                f"segments[{index}].version",
            )
        start_index = item.get("start_index")
        end_index = item.get("end_index")
        start_time = item.get("start_time", item.get("start_time_s"))
        end_time = item.get("end_time", item.get("end_time_s"))
        start_event = None
        end_event = None
        if item.get("start_event") is not None:
            start_event = _resolve_event(event_map, item["start_event"], points, f"segments[{index}].start_event")
            start_index = start_event["index"]
            start_time = start_event["time_s"]
        if item.get("end_event") is not None:
            end_event = _resolve_event(event_map, item["end_event"], points, f"segments[{index}].end_event")
            end_index = end_event["index"]
            end_time = end_event["time_s"]
        if start_index is None and start_time is not None:
            start_index = _index_from_time(points, float(start_time), f"segments[{index}].start_time")
        if end_index is None and end_time is not None:
            end_index = _index_from_time(points, float(end_time), f"segments[{index}].end_time")
        if start_index is None and start_time is None and end_index is not None:
            raise ExperimentError("INVALID_SEGMENT", f"У участка '{name}' не задано начало", f"segments[{index}]")
        if end_index is None and end_time is None and start_index is not None:
            end_index = count - 1
        if start_index is None or end_index is None:
            raise ExperimentError(
                "INVALID_SEGMENT",
                f"У участка '{name}' должны быть заданы границы по индексам, времени или событиям",
                f"segments[{index}]",
            )
        start_index = int(start_index)
        end_index = int(end_index)
        if start_index < 0 or start_index >= count or end_index < 0 or end_index >= count:
            raise ExperimentError(
                "SEGMENT_INDEX_OUT_OF_RANGE",
                f"Участок '{name}' выходит за границы траектории [0; {count - 1}]",
                f"segments[{index}]",
            )
        if end_index <= start_index:
            raise ExperimentError(
                "INVALID_SEGMENT_BOUNDS",
                f"Участок '{name}' должен иметь end_index больше start_index",
                f"segments[{index}]",
            )
        resolved_start_time = _time_at(points, start_index)
        resolved_end_time = _time_at(points, end_index)
        if start_time is not None and abs(float(start_time) - resolved_start_time) > 1e-6:
            # Время может быть задано между точками только при наличии времени.
            if points["times"][0] is not None:
                raise ExperimentError(
                    "SEGMENT_TIME_MISMATCH",
                    f"Начало участка '{name}' по времени {start_time} не совпадает с точкой {start_index} ({resolved_start_time})",
                    f"segments[{index}].start_time",
                )
        if end_time is not None and abs(float(end_time) - resolved_end_time) > 1e-6:
            if points["times"][0] is not None:
                raise ExperimentError(
                    "SEGMENT_TIME_MISMATCH",
                    f"Конец участка '{name}' по времени {end_time} не совпадает с точкой {end_index} ({resolved_end_time})",
                    f"segments[{index}].end_time",
                )
        result.append(
            {
                "name": name,
                "kind": str(item.get("kind") or item.get("type") or "custom"),
                "version": str(item.get("version") or trajectory_version or "1"),
                "start_index": start_index,
                "end_index": end_index,
                "start_time_s": resolved_start_time,
                "end_time_s": resolved_end_time,
                "start_event": start_event,
                "end_event": end_event,
                "description": str(item.get("description") or ""),
                "events_source": "events" if (start_event or end_event) else ("time" if (start_time is not None or end_time is not None) else "index"),
            }
        )
    # Проверяем упорядоченность и отсутствие перекрытия границ по индексам.
    ordered = sorted(result, key=lambda seg: (seg["start_index"], seg["end_index"]))
    for previous, current in zip(ordered, ordered[1:]):
        if current["start_index"] < previous["end_index"]:
            # Допускается общая граница, но не перекрытие интервалов.
            if current["start_index"] < previous["end_index"]:
                raise ExperimentError(
                    "SEGMENT_OVERLAP",
                    f"Участки '{previous['name']}' и '{current['name']}' перекрываются",
                    "segments",
                )
    return result


def _index_from_time(points: dict, time_value: float, field_name: str) -> int:
    """Находит точку с заданным временем."""
    times = points["times"]
    if not times or times[0] is None:
        raise ExperimentError("SEGMENT_TIME_UNAVAILABLE", "В траектории нет временной шкалы для границы по времени", field_name)
    for index, value in enumerate(times):
        if value is not None and abs(float(value) - float(time_value)) <= 1e-9:
            return index
    raise ExperimentError(
        "SEGMENT_TIME_NOT_FOUND",
        f"Время {time_value} отсутствует на сетке траектории",
        field_name,
    )


def _cumulative_length(positions: list[list[float]]) -> np.ndarray:
    """Накопленная длина пути по точкам."""
    values = np.zeros(len(positions), dtype=float)
    for index in range(len(positions) - 1):
        delta = np.asarray(positions[index + 1], dtype=float) - np.asarray(positions[index], dtype=float)
        values[index + 1] = values[index] + float(np.linalg.norm(delta))
    return values


def remap_segments(
    segments: Iterable[dict],
    source_trajectory: Any,
    target_trajectory: Any,
    *,
    target_version: Optional[str] = None,
    target_events: Optional[Any] = None,
    path_tolerance: float = 1e-4,
) -> dict:
    """Переносит границы участков на новую сетку после TOTG.

    Сначала используются подтверждённые события, затем монотонное
    сопоставление положения вдоль суставного пути. При повторе точки или
    остановке без события граница помечается недоступной с причиной.
    """
    source = _points_from_trajectory(source_trajectory)
    target = _points_from_trajectory(target_trajectory)
    source_lengths = _cumulative_length(source["positions"])
    target_lengths = _cumulative_length(target["positions"])
    total_source = float(source_lengths[-1]) if len(source_lengths) else 0.0
    total_target = float(target_lengths[-1]) if len(target_lengths) else 0.0
    target_event_map = _event_lookup(
        target_events if target_events is not None else (
            target_trajectory.get("events") if isinstance(target_trajectory, dict) else None
        )
    )
    source_valid = validate_segments(
        segments,
        source_trajectory,
        trajectory_version=getattr(source_trajectory, "get", lambda *_: None)("version") if isinstance(source_trajectory, dict) else None,
    )
    remapped = []
    unavailable = []
    for segment in source_valid:
        entry = copy.deepcopy(segment)
        entry["target_version"] = target_version
        for side in ("start", "end"):
            old_index = int(segment[f"{side}_index"])
            event_info = segment.get(f"{side}_event")
            new_index = None
            method = ""
            if event_info:
                event_name = event_info["event"]
                if event_name in target_event_map:
                    try:
                        resolved = _resolve_event(target_event_map, event_name, target, f"{segment['name']}.{side}_event")
                        new_index = resolved["index"]
                        method = "event"
                    except ExperimentError as exc:
                        unavailable.append({"segment": segment["name"], "boundary": side, "reason": exc.message})
                        new_index = None
                else:
                    unavailable.append(
                        {
                            "segment": segment["name"],
                            "boundary": side,
                            "reason": f"Событие '{event_name}' отсутствует на новой траектории",
                        }
                    )
            if new_index is None and not event_info:
                # Проверяем однозначность положения вдоль пути.
                if total_source <= 1e-12 or total_target <= 1e-12:
                    unavailable.append(
                        {
                            "segment": segment["name"],
                            "boundary": side,
                            "reason": "Нулевая длина пути: положение границы неоднозначно",
                        }
                    )
                else:
                    source_fraction = float(source_lengths[old_index] / total_source) if total_source > 0 else 0.0
                    target_progress = target_lengths / total_target if total_target > 0 else target_lengths
                    distances = np.abs(target_progress - source_fraction)
                    nearest = int(np.argmin(distances))
                    # Повтор точки или остановка без события дают несколько кандидатов.
                    near_candidates = np.where(distances <= max(float(path_tolerance), 1e-9) / max(total_target, 1e-9))[0]
                    ambiguous = False
                    if len(near_candidates) > 2:
                        positions_near = [target["positions"][int(i)] for i in near_candidates[:4]]
                        if len(positions_near) >= 2:
                            max_diff = max(
                                float(np.linalg.norm(np.asarray(pos) - np.asarray(positions_near[0])))
                                for pos in positions_near[1:]
                            )
                            if max_diff <= path_tolerance:
                                unavailable.append(
                                    {
                                        "segment": segment["name"],
                                        "boundary": side,
                                        "reason": "Остановка или повтор точки без события: граница неоднозначна",
                                    }
                                )
                                ambiguous = True
                    if not ambiguous:
                        position = np.asarray(target["positions"][nearest], dtype=float)
                        duplicate = [
                            i for i in range(len(target["positions"]))
                            if i != nearest and float(np.linalg.norm(np.asarray(target["positions"][i], dtype=float) - position)) <= path_tolerance
                        ]
                        if duplicate:
                            unavailable.append(
                                {
                                    "segment": segment["name"],
                                    "boundary": side,
                                    "reason": "Точка границы повторяется на новой траектории без события",
                                }
                            )
                        else:
                            new_index = nearest
                            method = "path_position"
            if new_index is None:
                entry[f"{side}_available"] = False
                entry[f"{side}_unavailable_reason"] = next(
                    (item["reason"] for item in unavailable if item["segment"] == segment["name"] and item["boundary"] == side),
                    "Граница не найдена",
                )
            else:
                entry[f"{side}_index"] = int(new_index)
                entry[f"{side}_time_s"] = _time_at(target, int(new_index))
                entry[f"{side}_available"] = True
                entry[f"{side}_unavailable_reason"] = ""
                entry[f"{side}_transfer_method"] = method
        entry["available"] = bool(entry.get("start_available", True) and entry.get("end_available", True))
        if entry["available"] and int(entry["end_index"]) <= int(entry["start_index"]):
            entry["available"] = False
            entry["reason"] = "После переноса границ конечная граница не больше начальной"
            unavailable.append({"segment": segment["name"], "boundary": "both", "reason": entry["reason"]})
        remapped.append(entry)
    return {
        "segments": remapped,
        "unavailable": unavailable,
        "full_trajectory_available": True,
        "method": "события, затем монотонное сопоставление положения вдоль пути",
        "target_version": target_version,
    }


def _integrate_rows(points: dict, start: int, end: int) -> dict:
    """Длительность и интеграл пути на включённом диапазоне точек."""
    times = points["times"]
    positions = points["positions"]
    duration = 0.0
    has_time = all(times[i] is not None for i in range(start, end + 1))
    if has_time:
        duration = float(times[end]) - float(times[start])
    length = 0.0
    for index in range(start, end):
        length += float(np.linalg.norm(np.asarray(positions[index + 1]) - np.asarray(positions[index])))
    return {
        "duration_s": duration if has_time else None,
        "length_rad": length,
        "point_count": end - start + 1,
    }


def segment_metrics(segments: Iterable[dict], trajectory: Any, *, trajectory_version: Optional[str] = None) -> dict:
    """Считает длительность, длину и точки каждого участка без двойного учёта."""
    points = _points_from_trajectory(trajectory)
    valid = validate_segments(segments, trajectory, trajectory_version=trajectory_version)
    items = []
    total_duration = 0.0
    total_length = 0.0
    time_available = True
    for segment in valid:
        values = _integrate_rows(points, segment["start_index"], segment["end_index"])
        if values["duration_s"] is None:
            time_available = False
        else:
            total_duration += values["duration_s"]
        total_length += values["length_rad"]
        items.append({**segment, **values})
    full = _integrate_rows(points, 0, len(points["positions"]) - 1)
    return {
        "segments": items,
        "full": full,
        "sums": {
            "duration_s": total_duration if time_available else None,
            "length_rad": total_length,
            "matches_full_duration": bool(time_available and full["duration_s"] is not None and abs(total_duration - full["duration_s"]) <= 1e-9),
            "matches_full_length": abs(total_length - full["length_rad"]) <= 1e-9,
            "rule": "смежные участки полуоткрытые; последняя точка включается один раз",
        },
    }


__all__ = [
    "validate_segments",
    "remap_segments",
    "segment_metrics",
]
