"""Повторный анализ сохранённых попыток и внешних источников без планирования.

Каждый анализ получает неизменяемый ``analysis_id`` и публикует таблицы
отдельно от исходных данных. Повторный TOTG изменяет только версию обработки
в новом анализе: исходные файлы не переписываются, вызовы ``plan()`` и число
независимых наблюдений не увеличиваются.
"""

from __future__ import annotations

import copy
import csv
import io
import json
import math
import time
import uuid
from typing import Any, Callable, Iterable, Optional

import numpy as np

from .artifacts import ArtifactManager
from .comparisons import plan_comparisons
from .contracts import ExperimentError, canonical_json, sha256_value
from .geometry import accuracy_metrics, clearance_metrics, jacobian_singularities, tcp_metrics
from .metrics import JOINT_NAMES, METRIC_KEYS, UNITS, joint_metrics, normalize_points
from . import motion
from .segments import segment_metrics, validate_segments
from .statistics import (
    descriptive_statistics,
    group_observations,
    reliability_metrics,
    wilson_interval,
)
from .store import ExperimentStore
from .trajectory import trajectory_to_dict


ANALYSIS_VERSION = "2"
MOTION_PROCESSING_VERSION = motion.MOTION_VERSION
_OBSERVATION_KEYS = (
    "operation_id", "case_id", "pipeline", "planner_id", "variant_id",
    "source", "source_kind", "processing_version", "scene_version",
)


def normalize_analysis_settings(settings: Optional[dict]) -> tuple[dict, dict]:
    """Проверяет настройки анализа и фиксирует эффективные значения для кеша."""
    raw = copy.deepcopy(settings or {})
    if "swept_volume" in raw:
        # Валидация выполняется до выделения памяти и до формирования идентификатора.
        motion.normalize_swept_volume_settings(raw)
    motion_info = motion.normalize_motion_settings(raw)
    result = copy.deepcopy(raw)
    result["frame_id"] = str(result.get("frame_id") or motion_info["frame_id"])
    result["swept_volume"] = copy.deepcopy(motion_info["effective"]["swept_volume"])
    return result, motion_info


def _json_safe(value: Any, *, drop_callables: bool = True) -> Any:
    if callable(value):
        return "<callable>" if not drop_callables else None
    if isinstance(value, dict):
        return {
            str(key): _json_safe(item, drop_callables=drop_callables)
            for key, item in value.items()
        }
    if isinstance(value, (list, tuple)):
        return [_json_safe(item, drop_callables=drop_callables) for item in value]
    if isinstance(value, (np.integer,)):
        return int(value)
    if isinstance(value, (np.floating,)):
        value = float(value)
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, (str, int, bool)) or value is None:
        return value
    return str(value)


def make_analysis_id(
    source_ids: Iterable[str],
    settings: dict,
    *,
    analysis_version: str = ANALYSIS_VERSION,
) -> str:
    """Детерминированный идентификатор версии анализа по входам и настройкам."""
    payload = {
        "source_ids": [str(item) for item in source_ids],
        "settings": _json_safe(settings),
        "analysis_version": str(analysis_version),
        "schema_version": "1",
    }
    return "ana_" + sha256_value(payload)[:20]


def _trajectory_from_any(value: Any) -> Optional[dict]:
    if value is None:
        return None
    if isinstance(value, dict):
        if value.get("version") == "raw" or "points" in value and isinstance(value.get("points"), list):
            if value.get("points") and isinstance(value["points"][0], dict) and "positions" in value["points"][0]:
                return copy.deepcopy(value)
        if "trajectory" in value:
            nested = _trajectory_from_any(value["trajectory"])
            if nested is not None:
                return nested
        if isinstance(value.get("joint_trajectory"), dict):
            return trajectory_to_dict(value)
        if isinstance(value.get("points"), list):
            return _record_from_points(value["points"])
    if isinstance(value, (list, tuple)):
        return _record_from_points(value)
    try:
        return trajectory_to_dict(value)
    except Exception:
        return None


def _record_from_points(points: list) -> dict:
    normalized = normalize_points(points)
    count = len(normalized["positions"])
    trajectory = {
        "joint_names": list(JOINT_NAMES),
        "points": [],
    }
    for index in range(count):
        time_value = normalized["times"][index]
        if time_value is None:
            time_value = float(index)
        sec = int(math.floor(float(time_value)))
        nanosec = int(round((float(time_value) - sec) * 1e9))
        point = {
            "positions": normalized["positions"][index],
            "velocities": (
                normalized["velocities"][index]
                if normalized["velocities"] is not None else None
            ),
            "accelerations": (
                normalized["accelerations"][index]
                if normalized["accelerations"] is not None else None
            ),
            "time_from_start": {"sec": sec, "nanosec": nanosec},
        }
        if isinstance(points[index], dict):
            for key in (
                "tcp_position", "tcp_orientation", "tcp", "orientation",
                "clearance_m", "distance_m", "collision", "closest_objects",
                "jacobian", "elbow_position_m", "elbow_position",
                "joint4_position", "self_collision",
            ):
                if key in points[index]:
                    point[key] = copy.deepcopy(points[index][key])
        trajectory["points"].append(point)
    return trajectory_to_dict(trajectory)


def _extract_trajectories(run: dict) -> dict[str, dict]:
    versions: dict[str, dict] = {}
    container = run.get("trajectories") or run.get("trajectory_versions")
    if isinstance(container, dict):
        for name, value in container.items():
            record = _trajectory_from_any(value)
            if record is not None:
                record["version"] = str(name)
                versions[str(name)] = record
    for name, keys in (
        ("raw", ("raw", "raw_trajectory", "trajectory_raw")),
        ("normalized", ("normalized", "normalized_trajectory", "trajectory_normalized", "trajectory")),
    ):
        if name in versions:
            continue
        for key in keys:
            if key in run and run[key] is not None:
                record = _trajectory_from_any(run[key])
                if record is not None:
                    record["version"] = name
                    versions[name] = record
                    break
    result = run.get("result") if isinstance(run.get("result"), dict) else {}
    for name in ("raw", "normalized", "trajectory"):
        if name not in versions and name in result:
            record = _trajectory_from_any(result[name])
            if record is not None:
                record["version"] = "normalized" if name == "trajectory" else name
                versions[record["version"]] = record
    if not versions and isinstance(run.get("points"), list):
        record = _trajectory_from_any(run.get("points"))
        if record is not None:
            record["version"] = "raw"
            versions["raw"] = record
    if not versions and isinstance(result.get("trajectories"), dict):
        for name, value in result["trajectories"].items():
            record = _trajectory_from_any(value)
            if record is not None:
                record["version"] = str(name)
                versions[str(name)] = record
    return versions


def _point_metric_values(record: dict, settings: dict) -> dict:
    """Считает суставные, TCP, зазорные и сингулярные показатели по точкам."""
    points = record.get("points") or []
    result: dict = {}
    if not points:
        return result
    metric_points = []
    has_joint_positions = False
    for point in points:
        time_seconds = point.get("time_from_start_s")
        if time_seconds is None and isinstance(point.get("time_from_start"), dict):
            time_seconds = float(point["time_from_start"].get("sec", 0)) + float(
                point["time_from_start"].get("nanosec", 0)
            ) * 1e-9
        if point.get("positions") is not None:
            has_joint_positions = True
        entry = {
            "time_from_start": float(time_seconds or 0.0),
            "positions": point.get("positions"),
            "velocities": point.get("velocities"),
            "accelerations": point.get("accelerations"),
        }
        metric_points.append(entry)
    if has_joint_positions:
        joint = joint_metrics(
            metric_points,
            limits=settings.get("joint_limits"),
            settings={
                **copy.deepcopy(settings.get("metric_settings") or {}),
                "planning_time_s": settings.get("planning_time_s"),
            },
        )
        result["joint_metrics"] = joint
        result["metrics"] = copy.deepcopy(joint.get("old_metrics") or {})
    else:
        result["joint_metrics"] = {
            "available": False,
            "reason": "положения суставов отсутствуют; суставные показатели недоступны",
        }
        result["metrics"] = {}
    # Зазоры: отдельные пороги дают отдельные строки в новом анализе.
    if settings.get("clearance_thresholds") is not None or any(
        "clearance_m" in point or "distance_m" in point for point in points
    ):
        distances = [
            point.get("clearance_m", point.get("distance_m"))
            for point in points
        ]
        collisions = [point.get("collision") for point in points]
        if any(value is not None for value in distances):
            time_grid = motion.normalize_time_grid(points)
            clearance_times = (
                time_grid["times"]
                if time_grid.get("available")
                else [None for _ in points]
            )
            clearance = clearance_metrics(
                distances,
                times=clearance_times,
                thresholds=settings.get("clearance_thresholds"),
                collisions=collisions if any(item is not None for item in collisions) else None,
                nearest_bodies=[point.get("closest_objects", point.get("nearest_bodies")) for point in points],
                self_distances=[
                    point.get("self_distance_m")
                    for point in points
                ] if any("self_distance_m" in point for point in points) else None,
                self_collisions=[
                    point.get("self_collision")
                    for point in points
                ] if any("self_collision" in point for point in points) else None,
                measurement_resolution_m=settings.get("measurement_resolution_m"),
            )
            result["clearance"] = clearance
            if clearance["environment"].get("available"):
                result["metrics"]["min_clearance_m"] = clearance["environment"]["minimum_m"]
                result["point_minima"] = distances
            result["max_clearance_m"] = (
                clearance["environment"].get("maximum_m")
                if clearance["environment"].get("available")
                else None
            )
    # TCP и точность при наличии пространственных полей.
    tcp_points = [
        point for point in points
        if "tcp_position" in point or "tcp" in point
    ]
    if tcp_points:
        result["tcp"] = tcp_metrics(tcp_points, frame_id=str(settings.get("frame_id") or "world"))
    if any("jacobian" in point for point in points):
        matrices = [point.get("jacobian") for point in points if "jacobian" in point]
        result["singularities"] = jacobian_singularities(
            matrices,
            times=[float(point.get("time_from_start_s") or 0.0) for point in points if "jacobian" in point],
            frame_id=str(settings.get("frame_id") or "world"),
            characteristic_length_m=settings.get("characteristic_length_m"),
            rank_tolerance=settings.get("rank_tolerance"),
        )
    if settings.get("target_position") is not None or settings.get("target_joints") is not None:
        last = points[-1]
        result["accuracy"] = accuracy_metrics(
            final_position=last.get("tcp_position") or last.get("tcp"),
            target_position=settings.get("target_position"),
            final_joints=last.get("positions"),
            target_joints=settings.get("target_joints"),
            tcp_points=[point.get("tcp_position") or point.get("tcp") for point in points]
            if all(point.get("tcp_position") or point.get("tcp") for point in points) else None,
            times=[float(point.get("time_from_start_s") or 0.0) for point in points],
            reference=settings.get("reference"),
            tolerances=settings.get("tolerances"),
            feed_rate=settings.get("feed_rate"),
            target_feed_rate=settings.get("target_feed_rate"),
        )
    segments = settings.get("segments")
    if segments:
        try:
            valid = validate_segments(segments, record)
            result["segments"] = segment_metrics(segments, record)
        except Exception as exc:
            result["segments"] = {"available": False, "reason": str(exc)}
    frame_id = str(settings.get("frame_id") or "world")
    geometry_metadata = record.get("geometry") if isinstance(record.get("geometry"), dict) else {}
    motion_block = motion.compute_motion_metrics(
        points,
        settings,
        version=str(record.get("version") or "raw"),
        frame_id=frame_id,
        processing_version=str(
            record.get("processing_version")
            or settings.get("motion_processing_version")
            or MOTION_PROCESSING_VERSION
        ),
        geometry_metadata=geometry_metadata,
    )
    # Если в записи уже были сохранены координаты опоры и идентичность модели,
    # используем их без обращения к текущей конфигурации.
    result["motion_metrics"] = motion_block
    record["motion_metrics"] = copy.deepcopy(motion_block)
    if isinstance(result.get("tcp"), dict):
        result["tcp"]["angular_acceleration"] = copy.deepcopy(
            motion_block.get("angular_acceleration")
        )
        if isinstance(result["tcp"].get("angular"), dict):
            result["tcp"]["angular"]["angular_acceleration"] = copy.deepcopy(
                motion_block.get("angular_acceleration")
            )
        result["tcp"]["linear_jerk"] = copy.deepcopy(motion_block.get("linear_jerk"))
    return result


def _observation_from_run(run: dict, settings: dict, *, validator=None, normalizer=None) -> dict:
    data = {key: copy.deepcopy(value) for key, value in run.items() if key not in ("trajectories", "raw", "normalized")}
    observation = {
        "observation_id": str(run.get("run_id", "")),
        "run_id": str(run.get("run_id", "")),
        "source_id": str(run.get("run_id", "")),
        "kind": "run",
        "series_id": str(run.get("series_id", "")),
        "experiment_id": str(run.get("experiment_id", "")),
        "operation_id": str(run.get("operation_id", "")),
        "case_id": str(run.get("case_id", "")),
        "variant_id": str(run.get("variant_id", "")),
        "pipeline": str(run.get("pipeline", "")),
        "planner_id": str(run.get("planner_id", "")),
        "source": str(run.get("source_kind", run.get("source", ""))),
        "processing_version": str(run.get("processing_version", run.get("run_version", ""))),
        "scene_version": str(((run.get("scene") or {}).get("version") if isinstance(run.get("scene"), dict) else "") or run.get("scene_version", "")),
        "outcome": str(run.get("outcome", "")),
        "code": str(run.get("code", "")),
        "message": str(run.get("message", "")),
        "warmup": bool(run.get("warmup", False)),
        "planning_time_s": run.get("planning_time_s"),
        "duration_s": run.get("duration_s"),
        "timeout_s": run.get("timeout_s"),
        "conditions": copy.deepcopy(run.get("conditions")),
        "metrics": copy.deepcopy(run.get("metrics") or {}),
        "stages": copy.deepcopy(run.get("stages") or {}),
        "raw_record": copy.deepcopy(run),
        "trajectories": _extract_trajectories(run),
        "processing": {},
        "validation": {},
        "retime_status": "not_requested",
    }
    # Метрики из существующих полей верхнего уровня, если их нет в metrics.
    for key in METRIC_KEYS:
        if key not in observation["metrics"] and run.get(key) is not None:
            observation["metrics"][key] = run.get(key)
    if observation["planning_time_s"] is not None:
        observation["metrics"]["planning_time_s"] = observation["planning_time_s"]
    _process_observation_trajectories(observation, settings, validator=validator, normalizer=normalizer)
    diagnostics: dict = {}
    for version, record in observation["trajectories"].items():
        diagnostics[version] = _point_metric_values(record, {**settings, "planning_time_s": observation["planning_time_s"]})
    observation["processing"] = diagnostics
    # Новые вычисленные метрики только при отсутствии готовых значений.
    for version, result in diagnostics.items():
        if version in ("normalized", "raw") or not observation["metrics"]:
            for key, value in (result.get("metrics") or {}).items():
                if key == "planning_time_s":
                    continue
                observation["metrics"].setdefault(key, value)
    observation["motion_metrics"] = {
        version: copy.deepcopy((result or {}).get("motion_metrics"))
        for version, result in diagnostics.items()
    }
    if settings.get("clearance_thresholds") is not None and isinstance(settings.get("clearance_thresholds"), (list, tuple)):
        # Новый порог всегда пересчитывает показатель текущего анализа.
        for result in diagnostics.values():
            if result.get("clearance", {}).get("environment", {}).get("available"):
                observation["metrics"]["min_clearance_m"] = result["clearance"]["environment"]["minimum_m"]
    return observation


def _process_observation_trajectories(
    observation: dict,
    settings: dict,
    *,
    validator=None,
    normalizer=None,
) -> None:
    """Повторно проверяет геометрию и при необходимости создаёт новую версию TOTG."""
    trajectories = observation.get("trajectories") or {}
    raw = trajectories.get("raw")
    # Повторный TOTG одного исходника: новая версия обработки, источник тот же.
    if settings.get("retime") or normalizer is not None:
        source = raw or trajectories.get("normalized")
        if source is not None and normalizer is not None:
            try:
                processed = normalizer(copy.deepcopy(source))
                if processed is not None:
                    record = _trajectory_from_any(processed)
                    if record is not None:
                        record["version"] = "normalized"
                        record["processing_version"] = str(
                            settings.get("processing_version")
                            or f"retime_{settings.get('retime') or 'analysis'}"
                        )
                        trajectories["normalized"] = record
                        observation["retime_status"] = "ok"
                else:
                    observation["retime_status"] = "failed"
                    observation["retime_reason"] = "нормализатор не вернул траекторию"
            except Exception as exc:
                observation["retime_status"] = "failed"
                observation["retime_reason"] = f"ошибка повторного TOTG: {exc}"
        elif source is not None and normalizer is None:
            observation["retime_status"] = "not_configured"
            observation["retime_reason"] = "нормализатор TOTG не передан"
    # Валидация геометрии повторяется для каждой доступной версии.
    validation = {}
    for version, record in trajectories.items():
        if validator is None:
            validation[version] = {
                "status": "not_run",
                "valid": None,
                "reason": "валидатор геометрии не передан",
            }
            continue
        try:
            verdict = validator(copy.deepcopy(record))
            validation[version] = (
                copy.deepcopy(verdict)
                if isinstance(verdict, dict)
                else {"status": "ok", "valid": bool(verdict), "reason": ""}
            )
            validation[version].setdefault("status", "ok" if validation[version].get("valid") is not False else "failed")
        except Exception as exc:
            validation[version] = {
                "status": "failed",
                "valid": False,
                "reason": str(exc),
            }
    observation["validation"] = validation
    observation["trajectories"] = trajectories


def _observation_from_source(source: dict, settings: dict, *, validator=None, normalizer=None) -> dict:
    data = source.get("data") or {}
    observation = {
        "observation_id": str(source.get("source_id", "")),
        "run_id": "",
        "source_id": str(source.get("source_id", "")),
        "kind": "source",
        "series_id": "",
        "experiment_id": "",
        "operation_id": str(data.get("operation_id", "")),
        "case_id": "",
        "variant_id": "",
        "pipeline": "",
        "planner_id": "",
        "source": str(source.get("kind", "import")),
        "source_kind": str(source.get("kind", "import")),
        "origin": str(source.get("origin", "")),
        "processing_version": str(data.get("processing_version", "")),
        "scene_version": str((data.get("analysis_scene") or {}).get("origin", "")),
        "outcome": "IMPORTED",
        "code": "OK",
        "message": "",
        "warmup": False,
        "planning_time_s": None,
        "duration_s": None,
        "timeout_s": None,
        "conditions": None,
        "metrics": {},
        "stages": {},
        "raw_record": copy.deepcopy(source),
        "trajectories": {},
        "processing": {},
        "validation": {},
        "retime_status": "not_requested",
        "provenance": {
            "confirmed": copy.deepcopy(source.get("confirmed") or {}),
            "reported": copy.deepcopy(source.get("reported") or {}),
            "computed": copy.deepcopy(source.get("computed") or {}),
            "unknown": list(source.get("unknown") or []),
        },
        "analysis_scene": copy.deepcopy(data.get("analysis_scene")),
        "origin_scene": copy.deepcopy(data.get("origin_scene")),
    }
    times = data.get("times") or []
    positions = data.get("positions") or []
    channels = data.get("channels") if isinstance(data.get("channels"), dict) else {}
    channel_names = (
        "tcp_positions", "tcp_orientations", "clearance_m", "elbow_positions",
        "self_distances", "self_collisions",
    )
    has_channels = any(
        isinstance(channels.get(name), list) and any(item is not None for item in channels.get(name) or [])
        for name in channel_names
    )
    count = len(positions) if positions else len(times)
    if count:
        points = []
        velocities = data.get("velocities")
        accelerations = data.get("accelerations")
        for index in range(count):
            if index < len(times):
                time_value = motion.resolve_point_time({"time_from_start_s": times[index]}, index)[0]
            else:
                time_value = None
            sec = int(math.floor(time_value)) if time_value is not None else 0
            nanosec = int(round((time_value - sec) * 1e9)) if time_value is not None else 0
            if nanosec >= 1_000_000_000:
                sec += 1
                nanosec -= 1_000_000_000
            point: dict[str, Any] = {
                "index": index,
                "time_from_start": {"sec": sec, "nanosec": nanosec},
                "time_from_start_s": float(time_value) if time_value is not None else None,
            }
            if positions and index < len(positions):
                point["positions"] = positions[index]
                point["velocities"] = velocities[index] if velocities else None
                point["accelerations"] = accelerations[index] if accelerations else None
            if isinstance(channels.get("tcp_positions"), list) and index < len(channels["tcp_positions"]):
                if channels["tcp_positions"][index] is not None:
                    point["tcp_position"] = copy.deepcopy(channels["tcp_positions"][index])
            if isinstance(channels.get("tcp_orientations"), list) and index < len(channels["tcp_orientations"]):
                if channels["tcp_orientations"][index] is not None:
                    point["tcp_orientation"] = copy.deepcopy(channels["tcp_orientations"][index])
            if isinstance(channels.get("clearance_m"), list) and index < len(channels["clearance_m"]):
                point["clearance_m"] = channels["clearance_m"][index]
            if isinstance(channels.get("elbow_positions"), list) and index < len(channels["elbow_positions"]):
                if channels["elbow_positions"][index] is not None:
                    point["elbow_position_m"] = copy.deepcopy(channels["elbow_positions"][index])
            if isinstance(channels.get("self_distances"), list) and index < len(channels["self_distances"]):
                if channels["self_distances"][index] is not None:
                    point["self_distance_m"] = channels["self_distances"][index]
            if isinstance(channels.get("self_collisions"), list) and index < len(channels["self_collisions"]):
                if channels["self_collisions"][index] is not None:
                    point["self_collision"] = bool(channels["self_collisions"][index])
            points.append(point)
        duration = (float(times[-1]) - float(times[0])) if len(times) >= 2 else 0.0
        record = {
            "schema_version": "iiwa-trajectory-v1",
            "version": "raw",
            "source": observation["source"],
            "joint_names": list(JOINT_NAMES),
            "point_count": len(points),
            "points": points,
            "times_s": [float(value) for value in times],
            "duration_s": duration,
            "channel_metadata": copy.deepcopy(data.get("channel_metadata") or {}),
            "geometry": copy.deepcopy(data.get("geometry") or {}),
        }
        observation["trajectories"]["raw"] = record
        observation["channel_metadata"] = copy.deepcopy(data.get("channel_metadata") or {})
    _process_observation_trajectories(observation, settings, validator=validator, normalizer=normalizer)
    for version, record in observation["trajectories"].items():
        observation["processing"][version] = _point_metric_values(
            record, {**settings, "planning_time_s": None}
        )
    observation["motion_metrics"] = {
        version: copy.deepcopy((result or {}).get("motion_metrics"))
        for version, result in observation["processing"].items()
    }
    for result in observation["processing"].values():
        for key, value in (result.get("metrics") or {}).items():
            if key == "planning_time_s":
                continue
            observation["metrics"].setdefault(key, value)
    # Анализ импорта не создаёт времени планирования.
    observation["metrics"].pop("planning_time_s", None)
    observation["planning_time_s"] = None
    return observation


def _group_key(observation: dict) -> dict:
    conditions = observation.get("conditions")
    conditions_key = (
        canonical_json(_json_safe(conditions))
        if conditions not in (None, "", {})
        else ""
    )
    return {
        "operation_id": str(observation.get("operation_id") or ""),
        "case_id": str(observation.get("case_id") or ""),
        "conditions": conditions_key,
        "pipeline": str(observation.get("pipeline") or ""),
        "planner_id": str(observation.get("planner_id") or ""),
        "variant_id": str(observation.get("variant_id") or ""),
        "source": str(observation.get("source") or observation.get("source_kind") or ""),
        "scene_version": str(observation.get("scene_version") or ""),
        "processing_version": str(observation.get("processing_version") or ""),
    }


def _metric_unit(key: str) -> str:
    return str(
        UNITS.get(key)
        or {
            "planning_time_s": "с",
            "length_rad": "рад",
            "duration_s": "с",
            "peak_velocity_rad_s": "рад/с",
            "peak_acceleration_rad_s2": "рад/с²",
            "peak_jerk_rad_s3": "рад/с³",
            "min_clearance_m": "м",
        }.get(key, "")
    )


def _motion_group_fields(observation: dict, version: str, block: dict, entry: dict) -> dict:
    return {
        **_group_key(observation),
        "trajectory_version": str(version),
        "method": str(entry.get("method") or ""),
        "settings_id": str(block.get("settings_id") or entry.get("settings_id") or ""),
    }


def _build_motion_helpers(observations: list[dict], *, analysis_id: str = "") -> dict:
    metric_rows: list[dict] = []
    sample_rows: list[dict] = []
    buckets: dict[str, dict] = {}
    order: list[str] = []
    for item in observations:
        run_id = str(item.get("run_id") or "")
        source_id = str(item.get("source_id") or "")
        observation_id = str(item.get("observation_id") or run_id or source_id)
        for version, result in (item.get("processing") or {}).items():
            block = (result or {}).get("motion_metrics")
            if not isinstance(block, dict):
                continue
            scalars = block.get("scalars") or {}
            processing_version = str(
                block.get("processing_version")
                or (item.get("trajectories") or {}).get(version, {}).get("processing_version")
                or item.get("processing_version")
                or ""
            )
            for key in motion.MOTION_METRIC_KEYS:
                entry = scalars.get(key) or {}
                base = {
                    "analysis_id": str(analysis_id),
                    "observation_id": observation_id,
                    "run_id": run_id,
                    "source_id": source_id,
                    "kind": str(item.get("kind") or ""),
                    "series_id": str(item.get("series_id") or ""),
                    "experiment_id": str(item.get("experiment_id") or ""),
                    "operation_id": str(item.get("operation_id") or ""),
                    "case_id": str(item.get("case_id") or ""),
                    "pipeline": str(item.get("pipeline") or ""),
                    "planner_id": str(item.get("planner_id") or ""),
                    "variant_id": str(item.get("variant_id") or ""),
                    "source": str(item.get("source") or item.get("source_kind") or ""),
                    "scene_version": str(item.get("scene_version") or ""),
                    "processing_version": processing_version,
                    "trajectory_version": str(version),
                    "version": str(version),
                    "metric_version": str(block.get("metric_version") or motion.MOTION_VERSION),
                    "frame_id": str(entry.get("frame_id") or block.get("frame_id") or "world"),
                    "settings_id": str(block.get("settings_id") or entry.get("settings_id") or ""),
                    "metric": key,
                    "unit": str(entry.get("unit") or motion.MOTION_METRIC_UNITS.get(key, "")),
                    "available": bool(entry.get("available")),
                    "value": entry.get("value") if entry.get("available") else None,
                    "reason": str(entry.get("reason") or ""),
                    "reason_code": str(entry.get("reason_code") or ""),
                    "method": str(entry.get("method") or ""),
                    "parameters": copy.deepcopy(entry.get("parameters") or {}),
                }
                metric_rows.append(base)
                group_fields = _motion_group_fields(item, version, block, entry)
                group_payload = {
                    **group_fields,
                    "metric": key,
                    "unit": base["unit"],
                }
                group_key = canonical_json(_json_safe(group_payload))
                if group_key not in buckets:
                    buckets[group_key] = {
                        "group": group_payload,
                        "values": [],
                        "run_ids": [],
                        "missing_run_ids": [],
                        "all_run_ids": [],
                        "warmup": [],
                    }
                    order.append(group_key)
                bucket = buckets[group_key]
                if item.get("warmup", False):
                    bucket["warmup"].append(run_id or source_id)
                    continue
                bucket["all_run_ids"].append(run_id or source_id)
                if base["available"] and base["value"] is not None:
                    bucket["values"].append(base["value"])
                    bucket["run_ids"].append(run_id or source_id)
                else:
                    bucket["values"].append(None)
                    bucket["missing_run_ids"].append(run_id or source_id)
            for sample in block.get("samples") or []:
                if not isinstance(sample, dict):
                    continue
                sample_rows.append(
                    {
                        "analysis_id": str(analysis_id),
                        "observation_id": observation_id,
                        "run_id": run_id,
                        "source_id": source_id,
                        "version": str(version),
                        "trajectory_version": str(version),
                        "processing_version": processing_version,
                        "kind": str(sample.get("kind") or ""),
                        "start_index": sample.get("start_index"),
                        "end_index": sample.get("end_index"),
                        "time_s": sample.get("time_s"),
                        "weight_s": sample.get("weight_s"),
                        "x": sample.get("x"),
                        "y": sample.get("y"),
                        "z": sample.get("z"),
                        "norm": sample.get("norm"),
                        "unit": str(sample.get("unit") or ""),
                        "frame_id": str(sample.get("frame_id") or block.get("frame_id") or "world"),
                        "method": str(sample.get("method") or ""),
                        "settings_id": str(sample.get("settings_id") or block.get("settings_id") or ""),
                    }
                )
    summary_rows: list[dict] = []
    statistics_rows: list[dict] = []
    motion_rows: list[dict] = []
    for group_key in order:
        bucket = buckets[group_key]
        stats = descriptive_statistics(bucket["values"])
        n = int(stats.get("n", 0))
        group = bucket["group"]
        common = {
            **group,
            "n": n,
            "missing": int(stats.get("missing", len(bucket["missing_run_ids"]))),
            "run_ids": list(bucket["run_ids"]),
            "all_run_ids": list(bucket["all_run_ids"]),
            "missing_run_ids": list(bucket["missing_run_ids"]),
            "warmup_excluded_run_ids": list(bucket["warmup"]),
        }
        summary_rows.append(
            {
                **common,
                "mean": stats.get("mean"),
                "median": stats.get("median"),
                "minimum": stats.get("minimum"),
                "maximum": stats.get("maximum"),
                "mean_of_minima": stats.get("mean"),
                "mean_of_run_minima": stats.get("mean"),
                "global_minimum": stats.get("minimum"),
                "minimum_overall": stats.get("minimum"),
                "source": "motion_metrics по версии; единица наблюдения — попытка и версия траектории",
                "method": "среднее по попыткам без взвешивания по числу точек; группировка по версии, методу и настройкам",
            }
        )
        statistics_rows.append(
            {
                **common,
                "statistics": stats,
            }
        )
        motion_rows.append(
            {
                **common,
                "mean": stats.get("mean"),
                "median": stats.get("median"),
                "minimum": stats.get("minimum"),
                "maximum": stats.get("maximum"),
                "q25": stats.get("q25"),
                "q50": stats.get("q50"),
                "q75": stats.get("q75"),
                "q05": stats.get("p05"),
                "q10": stats.get("p10"),
                "p25": stats.get("p25"),
                "p50": stats.get("p50"),
                "p75": stats.get("p75"),
                "p95": stats.get("p95"),
                "quartiles": {
                    "q25": stats.get("q25"),
                    "q50": stats.get("q50"),
                    "q75": stats.get("q75"),
                },
                "p95": stats.get("p95"),
                "count": int(stats.get("total_count", len(bucket["values"]))),
                "available_count": n,
                "missing_count": int(stats.get("missing", len(bucket["missing_run_ids"]))),
                "statistics": stats,
                "method": "описательная статистика по совместимым попыткам и версиям; прогрев исключён",
                "warmup_excluded_run_ids": list(bucket["warmup"]),
            }
        )
    return {
        "motion_metrics": metric_rows,
        "motion_samples": sample_rows,
        "motion_statistics": motion_rows,
        "summary_rows": summary_rows,
        "statistics_rows": statistics_rows,
    }


def build_motion_tables(observations: list[dict], *, analysis_id: str = "") -> dict:
    """Строит таблицы motion_metrics, motion_samples и motion_statistics."""
    helper = _build_motion_helpers(observations, analysis_id=analysis_id)
    return {
        "motion_metrics": helper["motion_metrics"],
        "motion_samples": helper["motion_samples"],
        "motion_statistics": helper["motion_statistics"],
    }


def build_summary_tables(
    observations: list[dict],
    settings: Optional[dict] = None,
    *,
    analysis_id: str = "",
) -> dict:
    """Строит сводки из идентификаторов попыток, а не из числа точек."""
    settings = dict(settings or {})
    measured = [item for item in observations if not item.get("warmup", False)]
    grouped: dict[str, dict] = {}
    group_order: list[str] = []
    for item in measured:
        key_dict = _group_key(item)
        key = canonical_json(key_dict)
        if key not in grouped:
            grouped[key] = {
                "group": key_dict,
                "observations": [],
                "skipped_warmup": [],
            }
            group_order.append(key)
        grouped[key]["observations"].append(item)
    for item in observations:
        if item.get("warmup", False):
            key_dict = _group_key(item)
            key = canonical_json(key_dict)
            if key in grouped:
                grouped[key]["skipped_warmup"].append(str(item.get("run_id") or item.get("source_id")))
    summary_mean: list[dict] = []
    statistics_rows: list[dict] = []
    reliability_rows: list[dict] = []
    for key in group_order:
        bucket = grouped[key]
        items = bucket["observations"]
        metric_names: set[str] = set()
        for item in items:
            metric_names.update((item.get("metrics") or {}).keys())
        for metric in sorted(metric_names):
            values: list[Any] = []
            value_run_ids: list[str] = []
            missing_run_ids: list[str] = []
            all_run_ids = [str(item.get("run_id") or item.get("source_id")) for item in items]
            point_minima: list[float] = []
            point_values: list[float] = []
            for item in items:
                observation_id = str(item.get("run_id") or item.get("source_id"))
                value = (item.get("metrics") or {}).get(metric)
                if value is None or isinstance(value, bool):
                    values.append(None)
                    missing_run_ids.append(observation_id)
                    continue
                try:
                    number = float(value)
                except (TypeError, ValueError):
                    values.append(None)
                    missing_run_ids.append(observation_id)
                    continue
                if not math.isfinite(number):
                    values.append(None)
                    missing_run_ids.append(observation_id)
                    continue
                values.append(number)
                value_run_ids.append(observation_id)
                for version_result in (item.get("processing") or {}).values():
                    clearance = version_result.get("clearance") or {}
                    env = clearance.get("environment") or {}
                    if metric == "min_clearance_m" and env.get("available"):
                        point_minima.append(float(env.get("minimum_m", number)))
                        raw_points = version_result.get("point_minima") or []
                        for point_value in raw_points:
                            if isinstance(point_value, (int, float)) and math.isfinite(float(point_value)):
                                point_values.append(float(point_value))
            stats = descriptive_statistics(values)
            n = int(stats.get("n", 0))
            mean = stats.get("mean")
            per_run_minima = [v for v in values if v is not None]
            global_minimum = min(point_values) if point_values else stats.get("minimum")
            mean_of_minima = (
                float(sum(point_minima) / len(point_minima))
                if point_minima else mean
            )
            summary_mean.append(
                {
                    **bucket["group"],
                    "metric": metric,
                    "unit": _metric_unit(metric),
                    "n": n,
                    "missing": int(stats.get("missing", len(missing_run_ids))),
                    "mean": mean,
                    "median": stats.get("median"),
                    "minimum": stats.get("minimum"),
                    "maximum": stats.get("maximum"),
                    "mean_of_minima": mean_of_minima,
                    "mean_of_run_minima": mean_of_minima,
                    "global_minimum": global_minimum,
                    "minimum_overall": global_minimum,
                    "run_ids": value_run_ids,
                    "all_run_ids": all_run_ids,
                    "missing_run_ids": missing_run_ids,
                    "warmup_excluded_run_ids": list(bucket["skipped_warmup"]),
                    "source": "записи попыток; единица наблюдения — попытка",
                    "method": "среднее по попыткам без взвешивания по числу точек",
                }
            )
            statistics_rows.append(
                {
                    **bucket["group"],
                    "metric": metric,
                    "unit": _metric_unit(metric),
                    "n": n,
                    "missing": int(stats.get("missing", len(missing_run_ids))),
                    "run_ids": value_run_ids,
                    "all_run_ids": all_run_ids,
                    "statistics": stats,
                }
            )
        # Доли и надёжность по группе и по всем попыткам группы.
        reliability = reliability_metrics(items)
        reliability_rows.append(
            {
                **bucket["group"],
                "n": len(items),
                "run_ids": [str(item.get("run_id") or item.get("source_id")) for item in items],
                **copy.deepcopy(reliability),
            }
        )
    motion_helper = _build_motion_helpers(observations, analysis_id=analysis_id)
    summary_mean.extend(motion_helper["summary_rows"])
    statistics_rows.extend(motion_helper["statistics_rows"])
    return {
        "summary_mean": summary_mean,
        "statistics": statistics_rows,
        "success_rates": reliability_rows,
        "reliability": reliability_metrics(observations),
        "warmup_excluded": [
            str(item.get("run_id") or item.get("source_id"))
            for item in observations if item.get("warmup", False)
        ],
        "motion_metrics": motion_helper["motion_metrics"],
        "motion_samples": motion_helper["motion_samples"],
        "motion_statistics": motion_helper["motion_statistics"],
    }


def _flatten_for_csv(value: Any) -> str:
    if value is None:
        return ""
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, (dict, list, tuple)):
        return json.dumps(_json_safe(value), ensure_ascii=False, sort_keys=True)
    if isinstance(value, float):
        return repr(value)
    return str(value)


def _table_to_csv(rows: list[dict]) -> str:
    if not rows:
        return ""
    columns: list[str] = []
    for row in rows:
        for key in row:
            if key not in columns:
                columns.append(str(key))
    buffer = io.StringIO()
    writer = csv.writer(buffer, lineterminator="\n")
    writer.writerow(columns)
    for row in rows:
        if not isinstance(row, dict):
            row = {"value": row}
        writer.writerow([_flatten_for_csv(row.get(column)) for column in columns])
    return buffer.getvalue()


_UNSET = object()


def collect_observations(
    source_ids: Iterable[str],
    settings: Optional[dict] = None,
    *,
    store: ExperimentStore,
    validator: Optional[Callable[[dict], Any]] = None,
    normalizer: Optional[Callable[[dict], Any]] = None,
) -> list[dict]:
    """Загружает попытки/источники в наблюдения для анализа и экспорта."""
    settings_dict = copy.deepcopy(settings or {})
    observations: list[dict] = []
    for source_id in (str(item) for item in source_ids):
        run = store.get_run(source_id)
        if run is not None:
            observations.append(
                _observation_from_run(run, settings_dict, validator=validator, normalizer=normalizer)
            )
            continue
        source = store.get_source(source_id)
        if source is not None:
            observations.append(
                _observation_from_source(source, settings_dict, validator=validator, normalizer=normalizer)
            )
            continue
        raise ExperimentError(
            "SOURCE_NOT_FOUND",
            f"Источник или попытка '{source_id}' не найдены в хранилище",
            "source_ids",
        )
    return observations


def analyze(
    source_ids: Iterable[str],
    settings: Optional[dict] = None,
    *,
    store: Optional[ExperimentStore] = None,
    validator: Optional[Callable[[dict], Any]] = None,
    normalizer: Optional[Callable[[dict], Any]] = None,
    coordinator: Any = None,
    bind_publish: bool = True,
) -> dict:
    """Анализирует сохранённые попытки/источники и фиксирует неизменяемый результат."""
    if store is None and coordinator is not None:
        store = getattr(coordinator, "store", None)
    if store is None:
        raise ExperimentError(
            "STORE_REQUIRED",
            "Для анализа не передано хранилище экспериментов",
            "store",
        )
    ids = [str(item) for item in source_ids]
    if not ids:
        raise ExperimentError("EMPTY_ANALYSIS", "Список источников анализа не должен быть пустым", "source_ids")
    settings_dict, motion_info = normalize_analysis_settings(settings)
    settings_safe = _json_safe(settings_dict)
    analysis_version = str(settings_dict.get("analysis_version") or ANALYSIS_VERSION)
    explicit_id = str(settings_dict.get("analysis_id") or "")
    identifier = explicit_id or make_analysis_id(
        ids, settings_dict, analysis_version=analysis_version
    )
    existing = store.get_analysis(identifier)
    if existing is not None:
        existing_sources = [str(item) for item in (existing.get("source_ids") or [])]
        existing_settings = (existing.get("params") or {}).get("settings")
        if existing_sources != ids or canonical_json(_json_safe(existing_settings)) != canonical_json(settings_safe):
            raise ExperimentError(
                "ANALYSIS_ID_CONFLICT",
                (
                    f"Явно переданный идентификатор анализа '{identifier}' уже связан "
                    "с другим набором входов или настроек; результат не перезаписан"
                ),
                "analysis_id",
            )
        existing = copy.deepcopy(existing)
        existing["immutable"] = True
        existing["reused"] = True
        tables = existing.get("tables") or {}
        if "checksum" in tables:
            existing.setdefault("checksum", tables["checksum"])
        if "manifest" in tables:
            existing.setdefault("manifest", copy.deepcopy(tables["manifest"]))
        existing.setdefault("planning_calls", 0)
        existing["independent_observations"] = len(
            {str(item) for item in existing_sources}
        )
        return existing
    observations: list[dict] = []
    for source_id in ids:
        run = store.get_run(source_id)
        if run is not None:
            observations.append(
                _observation_from_run(run, settings_dict, validator=validator, normalizer=normalizer)
            )
            continue
        source = store.get_source(source_id)
        if source is not None:
            observations.append(
                _observation_from_source(source, settings_dict, validator=validator, normalizer=normalizer)
            )
            continue
        raise ExperimentError(
            "SOURCE_NOT_FOUND",
            f"Источник или попытка '{source_id}' не найдены в хранилище",
            "source_ids",
        )
    created_at = time.time()
    run_table = []
    timeseries_rows = []
    for observation in observations:
        run_table.append(
            {
                "observation_id": observation["observation_id"],
                "run_id": observation.get("run_id", ""),
                "source_id": observation.get("source_id", ""),
                "kind": observation.get("kind", ""),
                "series_id": observation.get("series_id", ""),
                "experiment_id": observation.get("experiment_id", ""),
                "operation_id": observation.get("operation_id", ""),
                "case_id": observation.get("case_id", ""),
                "pipeline": observation.get("pipeline", ""),
                "planner_id": observation.get("planner_id", ""),
                "variant_id": observation.get("variant_id", ""),
                "source": observation.get("source", ""),
                "processing_version": observation.get("processing_version", ""),
                "scene_version": observation.get("scene_version", ""),
                "outcome": observation.get("outcome", ""),
                "code": observation.get("code", ""),
                "message": observation.get("message", ""),
                "warmup": bool(observation.get("warmup", False)),
                "planning_time_s": observation.get("planning_time_s"),
                "duration_s": observation.get("duration_s"),
                "timeout_s": observation.get("timeout_s"),
                "metrics": copy.deepcopy(observation.get("metrics") or {}),
                "validation": copy.deepcopy(observation.get("validation") or {}),
                "retime_status": observation.get("retime_status", ""),
                "retime_reason": observation.get("retime_reason", ""),
                "point_metric_sources": {
                    version: result.get("metrics")
                    for version, result in (observation.get("processing") or {}).items()
                },
                "motion_metrics": {
                    version: copy.deepcopy(result.get("motion_metrics"))
                    for version, result in (observation.get("processing") or {}).items()
                },
                "channel_metadata": copy.deepcopy(observation.get("channel_metadata") or {}),
                "parameter_verification": copy.deepcopy(
                    observation.get("raw_record", {}).get("parameter_verification") or {}
                ),
            }
        )
        for version, trajectories in (observation.get("trajectories") or {}).items():
            for point in trajectories.get("points") or []:
                timeseries_rows.append(
                    {
                        "observation_id": observation["observation_id"],
                        "run_id": observation.get("run_id", ""),
                        "version": version,
                        "processing_version": trajectories.get("processing_version")
                        or observation.get("processing_version", ""),
                        "point_index": point.get("index"),
                        "time_s": point.get("time_from_start_s"),
                        "time_sec": (point.get("time_from_start") or {}).get("sec"),
                        "time_nanosec": (point.get("time_from_start") or {}).get("nanosec"),
                        "positions": point.get("positions"),
                        "velocities": point.get("velocities"),
                        "accelerations": point.get("accelerations"),
                        "tcp_position": point.get("tcp_position", point.get("tcp")),
                        "tcp_orientation": point.get("tcp_orientation", point.get("orientation")),
                        "clearance_m": point.get("clearance_m", point.get("distance_m")),
                        "collision": point.get("collision"),
                        "singular_values": (point.get("singularities") or {}).get("singular_values"),
                        "status": observation.get("outcome", ""),
                    }
                )
    summaries = build_summary_tables(observations, settings_dict, analysis_id=identifier)
    tables: dict[str, Any] = {
        "runs": run_table,
        "timeseries": timeseries_rows,
        "summary_mean": summaries["summary_mean"],
        "statistics": summaries["statistics"],
        "success_rates": summaries["success_rates"],
        "reliability": summaries["reliability"],
        "warmup_excluded": summaries["warmup_excluded"],
        "motion_metrics": summaries["motion_metrics"],
        "motion_samples": summaries["motion_samples"],
        "motion_statistics": summaries["motion_statistics"],
        "joints_summary": [],
        "segments": [],
        "geometry": [],
        "comparisons": [],
    }
    for observation in observations:
        for version, result in (observation.get("processing") or {}).items():
            tables["geometry"].append(
                {
                    "analysis_id": identifier,
                    "observation_id": observation["observation_id"],
                    "run_id": observation.get("run_id", ""),
                    "source_id": observation.get("source_id", ""),
                    "version": version,
                    "processing_version": observation.get("processing_version", ""),
                    "clearance": copy.deepcopy(result.get("clearance")),
                    "tcp": copy.deepcopy(result.get("tcp")),
                    "singularities": copy.deepcopy(result.get("singularities")),
                    "accuracy": copy.deepcopy(result.get("accuracy")),
                    "motion_metrics": copy.deepcopy(result.get("motion_metrics")),
                    "validation": copy.deepcopy((observation.get("validation") or {}).get(version)),
                }
            )
    # Дополнительные таблицы суставов и участков из обработки версий.
    for observation in observations:
        for version, result in (observation.get("processing") or {}).items():
            joint = result.get("joint_metrics") or {}
            for entry in (joint.get("geometry") or {}).get("per_joint", []):
                tables["joints_summary"].append(
                    {
                        "observation_id": observation["observation_id"],
                        "version": version,
                        **copy.deepcopy(entry),
                    }
                )
            segments = result.get("segments") or {}
            if segments.get("segments"):
                for item in segments["segments"]:
                    tables["segments"].append(
                        {
                            "observation_id": observation["observation_id"],
                            "version": version,
                            **copy.deepcopy(item),
                        }
                    )
    # План сравнений выполняется заранее заданным семейством при наличии настроек.
    if settings_dict.get("comparisons"):
        groups = {}
        for name, definition in (settings_dict.get("groups") or {}).items():
            values = [
                observation.get("metrics", {}).get(definition.get("metric", "planning_time_s"))
                for observation in observations
                if observation.get("run_id") in set(definition.get("run_ids", []))
            ]
            groups[name] = {
                "values": [value for value in values if value is not None],
                "by_id": {
                    str(observation.get("run_id")): observation.get("metrics", {}).get(definition.get("metric", "planning_time_s"))
                    for observation in observations
                    if str(observation.get("run_id")) in set(definition.get("run_ids", []))
                },
            }
        tables["comparisons"] = [plan_comparisons(groups, list(settings_dict.get("comparisons") or []))]
    # Публикация таблиц в неизменяемые файлы анализа.
    manifest: dict = {}
    manager = ArtifactManager(store)
    for name, table in tables.items():
        payload = _json_safe(table)
        json_text = json.dumps(
            payload, ensure_ascii=False, sort_keys=True, allow_nan=False, indent=2
        )
        csv_text = _table_to_csv(payload if isinstance(payload, list) else [{"value": payload}])
        json_pub = manager.publish(
            identifier,
            "tables",
            json_text.encode("utf-8"),
            name=f"{name}.json",
            owner_type="analysis",
        )
        csv_pub = manager.publish(
            identifier,
            "tables",
            csv_text.encode("utf-8"),
            name=f"{name}.csv",
            owner_type="analysis",
        )
        manifest[name] = {
            "json": {
                "rel_path": json_pub["rel_path"],
                "sha256": json_pub["sha256"],
                "size": json_pub["size"],
            },
            "csv": {
                "rel_path": csv_pub["rel_path"],
                "sha256": csv_pub["sha256"],
                "size": csv_pub["size"],
            },
        }
    checksum = sha256_value(
        {
            "source_ids": ids,
            "settings": settings_safe,
            "tables": tables,
            "analysis_version": analysis_version,
        }
    )
    full_tables = {
        **tables,
        "manifest": manifest,
        "checksum": checksum,
    }
    saved = store.save_analysis(
        identifier,
        experiment_id=str(settings_dict.get("experiment_id") or ""),
        series_id=str(settings_dict.get("series_id") or ""),
        params={
            "settings": settings_safe,
            "source_ids": ids,
            "observation_ids": [item["observation_id"] for item in observations],
            "planning_calls": 0,
            "note": "анализ не вызывает планировщик и не меняет исходные данные",
        },
        source_ids=ids,
        tables=full_tables,
        complete=True,
        parent_id=settings_dict.get("parent_id"),
        analysis_version=analysis_version,
        created_at=created_at,
    )
    saved = copy.deepcopy(saved)
    saved["immutable"] = True
    saved["reused"] = False
    saved["checksum"] = checksum
    saved["manifest"] = copy.deepcopy(manifest)
    saved["independent_observations"] = len(
        {str(item.get("run_id") or item.get("source_id")) for item in observations}
    )
    saved["planning_calls"] = 0
    saved["motion_settings_id"] = motion_info["settings_id"]
    saved["effective_settings"] = copy.deepcopy(settings_safe)
    return saved


def summarize_runs(
    run_ids: Iterable[str],
    settings: Optional[dict] = None,
    *,
    store: Optional[ExperimentStore] = None,
) -> dict:
    """Сводка средних и статистик по идентификаторам попыток."""
    return analyze(run_ids, settings or {}, store=store)


def analysis_table(analysis: dict, name: str) -> Any:
    """Возвращает таблицу анализа по имени или поднимает понятную ошибку."""
    tables = analysis.get("tables") or {}
    if name not in tables:
        raise ExperimentError(
            "ANALYSIS_TABLE_NOT_FOUND",
            f"Таблица анализа '{name}' отсутствует",
            "name",
        )
    return copy.deepcopy(tables[name])


def export_analysis_table_csv(analysis: dict, name: str) -> str:
    table = analysis_table(analysis, name)
    if isinstance(table, list):
        return _table_to_csv(_json_safe(table))
    return _table_to_csv([{"value": _json_safe(table)}])


__all__ = [
    "ANALYSIS_VERSION",
    "MOTION_PROCESSING_VERSION",
    "make_analysis_id",
    "normalize_analysis_settings",
    "collect_observations",
    "analyze",
    "summarize_runs",
    "build_summary_tables",
    "build_motion_tables",
    "analysis_table",
    "export_analysis_table_csv",
]
