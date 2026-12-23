"""Сравнение планировщиков: профиль, метрики, сводка и экспорт JSON/CSV.

Модуль не отправляет команды исполнителю и не зависит от контроллеров:
он загружает профиль бенчмарка, считает метрики нормализованной траектории
(длина в радианах, длительность по временным меткам в секундах, пики
скорости, ускорения и рывка, минимальный зазор в метрах), строит
воспроизводимую сводку из отдельных записей и сериализует одну и ту же
серию в JSON и CSV с явными единицами и параметрами дискретизации.
Отсутствующие метрики обозначаются None (в JSON — null, в CSV — пустая
ячейка) и никогда не заменяются нулём.
"""

from __future__ import annotations

import csv
import io
import json
import math
from pathlib import Path
from typing import Any, Iterable

import numpy as np
import yaml


JOINT_NAMES = [f"joint{i}" for i in range(1, 8)]

METRIC_KEYS = (
    "planning_time_s",
    "length_rad",
    "duration_s",
    "peak_velocity_rad_s",
    "peak_acceleration_rad_s2",
    "peak_jerk_rad_s3",
    "min_clearance_m",
)

METRIC_UNITS = {
    "planning_time_s": "с",
    "length_rad": "рад",
    "duration_s": "с",
    "peak_velocity_rad_s": "рад/с",
    "peak_acceleration_rad_s2": "рад/с^2",
    "peak_jerk_rad_s3": "рад/с^3",
    "min_clearance_m": "м",
}

SUMMARY_METRIC_FIELDS = (
    ("planning_time_s", "planning_time"),
    ("length_rad", "length"),
    ("duration_s", "duration"),
    ("peak_velocity_rad_s", "peak_velocity"),
    ("peak_acceleration_rad_s2", "peak_acceleration"),
    ("peak_jerk_rad_s3", "peak_jerk"),
    ("min_clearance_m", "min_clearance"),
)

DEFAULT_BENCHMARK_PROFILE = {
    "benchmark": {
        "repeats": 4,
        "timeout_s": 5.0,
        "planning_time_s": 3.0,
        "planning_attempts": 1,
        "velocity_scaling": 0.3,
        "acceleration_scaling": 0.3,
        "discretization_step_s": 0.01,
        "parametrization": "moveit_time_optimal",
        "path_tolerance_rad": 0.00001,
        "jerk_method": "finite_difference_acceleration",
        "clearance_method": "collision_distance_sampling",
        "clearance_group": "iiwa_arm",
        "max_repeats": 20,
        "max_runs": 64,
    }
}

DEFAULT_EXPERIMENTS_PROFILE = {
    "storage_root": "~/.local/share/iiwa_experiments",
    "quota_bytes": 1024 * 1024 * 1024,
    "reserve_bytes": 64 * 1024 * 1024,
    "max_import_bytes": 16 * 1024 * 1024,
    "max_total_runs": 1000,
    "preparation_ttl_s": 900.0,
    "transfer_ttl_s": 3600.0,
    "chunk_bytes": 256 * 1024,
    "estimated_bytes_per_attempt": 1024 * 1024,
}


CSV_COLUMNS = [
    "series_id",
    "index",
    "planner",
    "pipeline",
    "planner_id",
    "repeat",
    "seed",
    "outcome",
    "code",
    "message",
    "success",
    "timed_out",
    "cancelled",
    "has_metrics",
    "missing_metrics",
    "planning_time_s",
    "length_rad",
    "duration_s",
    "peak_velocity_rad_s",
    "peak_acceleration_rad_s2",
    "peak_jerk_rad_s3",
    "min_clearance_m",
    "units",
    "discretization_step_s",
    "parametrization",
    "revision",
    "epoch",
    "repeats",
    "moveit_version",
    "ompl_version",
    "summary_json",
]


class BenchmarkError(RuntimeError):
    """Ошибка запроса сравнения планировщиков с кодом и русской причиной."""

    def __init__(self, code: str, message: str):
        self.code = str(code)
        self.message = str(message)
        super().__init__(self.message)


class BenchmarkCode:
    """Стабильные машинные коды сервисов сравнения планировщиков."""

    OK = "OK"
    INVALID_REQUEST = "INVALID_REQUEST"
    INVALID_PROFILE = "INVALID_PROFILE"
    PLANNER_SELECTION_REQUIRED = "PLANNER_SELECTION_REQUIRED"
    DUPLICATE_PLANNER = "DUPLICATE_PLANNER"
    PLANNER_NOT_FOUND = "PLANNER_NOT_FOUND"
    PLANNER_INCOMPATIBLE = "PLANNER_INCOMPATIBLE"
    PLANNER_GOAL_UNSUPPORTED = "PLANNER_GOAL_UNSUPPORTED"
    INVALID_GOAL_TYPE = "INVALID_GOAL_TYPE"
    INVALID_TIMEOUT = "INVALID_TIMEOUT"
    INVALID_SCALING = "INVALID_SCALING"
    INVALID_REPEATS = "INVALID_REPEATS"
    SERIES_EXISTS = "BENCHMARK_SERIES_EXISTS"
    SERIES_NOT_FOUND = "BENCHMARK_SERIES_NOT_FOUND"
    SERIES_NOT_ACTIVE = "BENCHMARK_SERIES_NOT_ACTIVE"
    INVALID_FORMAT = "INVALID_BENCHMARK_FORMAT"
    INVALID_TRAJECTORY = "INVALID_TRAJECTORY"
    INVALID_SCENE = "INVALID_SCENE"
    PLANNING_FAILED = "PLANNING_FAILED"
    PLANNER_TIMEOUT = "PLANNER_TIMEOUT"
    CANCELLED = "BENCHMARK_CANCELLED"
    PARAMETRIZATION_FAILED = "PARAMETRIZATION_FAILED"
    CLEARANCE_FAILED = "CLEARANCE_FAILED"
    EXPORT_FAILED = "BENCHMARK_EXPORT_FAILED"

    OUTCOME_SUCCESS = "SUCCESS"
    OUTCOME_FAILED = "FAILED"
    OUTCOME_TIMEOUT = "TIMEOUT"
    OUTCOME_CANCELLED = "CANCELLED"


def _merge(defaults: dict, overrides: dict) -> dict:
    """Рекурсивно объединяет значения профиля по умолчанию с файлом."""
    result = dict(defaults)
    for key, value in (overrides or {}).items():
        if isinstance(value, dict) and isinstance(result.get(key), dict):
            result[key] = _merge(result[key], value)
        else:
            result[key] = value
    return result


def _require_finite_positive(value: Any, key: str) -> float:
    """Проверяет положительное конечное число параметра профиля."""
    if isinstance(value, bool):
        raise BenchmarkError(
            BenchmarkCode.INVALID_PROFILE,
            f"Параметр профиля бенчмарка '{key}' должен быть числом",
        )
    try:
        result = float(value)
    except (TypeError, ValueError) as exc:
        raise BenchmarkError(
            BenchmarkCode.INVALID_PROFILE,
            f"Параметр профиля бенчмарка '{key}' должен быть числом: {value!r}",
        ) from exc
    if not math.isfinite(result) or result <= 0.0:
        raise BenchmarkError(
            BenchmarkCode.INVALID_PROFILE,
            f"Параметр профиля бенчмарка '{key}' должен быть положительным конечным числом",
        )
    return result


def _require_scaling(value: Any, key: str) -> float:
    """Проверяет масштаб скорости или ускорения в диапазоне (0, 1]."""
    result = _require_finite_positive(value, key)
    if result > 1.0:
        raise BenchmarkError(
            BenchmarkCode.INVALID_PROFILE,
            f"Параметр профиля бенчмарка '{key}' должен быть в диапазоне (0, 1]",
        )
    return result


def _require_positive_int(value: Any, key: str) -> int:
    """Проверяет положительное целое число параметра профиля."""
    if isinstance(value, bool):
        raise BenchmarkError(
            BenchmarkCode.INVALID_PROFILE,
            f"Параметр профиля бенчмарка '{key}' должен быть целым числом",
        )
    try:
        result = int(value)
    except (TypeError, ValueError) as exc:
        raise BenchmarkError(
            BenchmarkCode.INVALID_PROFILE,
            f"Параметр профиля бенчмарка '{key}' должен быть целым числом: {value!r}",
        ) from exc
    if result <= 0:
        raise BenchmarkError(
            BenchmarkCode.INVALID_PROFILE,
            f"Параметр профиля бенчмарка '{key}' должен быть положительным целым числом",
        )
    return result


def _require_nonnegative_int(value: Any, key: str) -> int:
    """Проверяет неотрицательное целое число параметра профиля."""
    if isinstance(value, bool):
        raise BenchmarkError(
            BenchmarkCode.INVALID_PROFILE,
            f"Параметр профиля '{key}' должен быть целым числом",
        )
    try:
        result = int(value)
    except (TypeError, ValueError) as exc:
        raise BenchmarkError(
            BenchmarkCode.INVALID_PROFILE,
            f"Параметр профиля '{key}' должен быть целым числом: {value!r}",
        ) from exc
    if result < 0:
        raise BenchmarkError(
            BenchmarkCode.INVALID_PROFILE,
            f"Параметр профиля '{key}' не может быть отрицательным",
        )
    return result


def load_benchmark_profile(path: str | Path | None) -> dict:
    """Загружает и проверяет профиль сравнения планировщиков."""
    data: dict = {}
    if path:
        profile_path = Path(str(path))
        if not profile_path.is_file():
            raise BenchmarkError(
                BenchmarkCode.INVALID_PROFILE,
                f"Файл профиля бенчмарка не найден: {profile_path}",
            )
        try:
            loaded = yaml.safe_load(profile_path.read_text(encoding="utf-8"))
        except Exception as exc:
            raise BenchmarkError(
                BenchmarkCode.INVALID_PROFILE,
                f"Не удалось разобрать профиль бенчмарка '{profile_path}': {exc}",
            ) from exc
        if loaded is None:
            loaded = {}
        if not isinstance(loaded, dict):
            raise BenchmarkError(
                BenchmarkCode.INVALID_PROFILE,
                f"Корень профиля бенчмарка должен быть словарём: {profile_path}",
            )
        data = loaded
    merged = _merge(DEFAULT_BENCHMARK_PROFILE, data)
    section = merged.get("benchmark")
    if not isinstance(section, dict):
        raise BenchmarkError(
            BenchmarkCode.INVALID_PROFILE,
            "В профиле бенчмарка отсутствует секция benchmark",
        )
    result = {
        "repeats": _require_positive_int(section.get("repeats"), "benchmark.repeats"),
        "timeout_s": _require_finite_positive(section.get("timeout_s"), "benchmark.timeout_s"),
        "planning_time_s": _require_finite_positive(
            section.get("planning_time_s"), "benchmark.planning_time_s"
        ),
        "planning_attempts": _require_positive_int(
            section.get("planning_attempts"), "benchmark.planning_attempts"
        ),
        "velocity_scaling": _require_scaling(
            section.get("velocity_scaling"), "benchmark.velocity_scaling"
        ),
        "acceleration_scaling": _require_scaling(
            section.get("acceleration_scaling"), "benchmark.acceleration_scaling"
        ),
        "discretization_step_s": _require_finite_positive(
            section.get("discretization_step_s"), "benchmark.discretization_step_s"
        ),
        "path_tolerance_rad": _require_finite_positive(
            section.get("path_tolerance_rad", 0.001), "benchmark.path_tolerance_rad"
        ),
        "parametrization": str(section.get("parametrization") or "").strip(),
        "jerk_method": str(section.get("jerk_method") or "").strip(),
        "clearance_method": str(section.get("clearance_method") or "").strip(),
        "clearance_group": str(section.get("clearance_group") or "iiwa_arm").strip(),
        "max_repeats": _require_positive_int(section.get("max_repeats"), "benchmark.max_repeats"),
        "max_runs": _require_positive_int(section.get("max_runs"), "benchmark.max_runs"),
    }
    if not result["parametrization"]:
        raise BenchmarkError(
            BenchmarkCode.INVALID_PROFILE,
            "В профиле бенчмарка не указан способ параметризации",
        )
    if not result["jerk_method"]:
        raise BenchmarkError(
            BenchmarkCode.INVALID_PROFILE,
            "В профиле бенчмарка не указан способ оценки рывка",
        )
    if not result["clearance_method"]:
        raise BenchmarkError(
            BenchmarkCode.INVALID_PROFILE,
            "В профиле бенчмарка не указан способ оценки зазора",
        )
    raw_experiments = merged.get("experiments")
    if raw_experiments is None:
        raw_experiments = {}
    if not isinstance(raw_experiments, dict):
        raise BenchmarkError(
            BenchmarkCode.INVALID_PROFILE,
            "Секция 'experiments' профиля бенчмарка должна быть объектом",
        )
    exp = dict(DEFAULT_EXPERIMENTS_PROFILE)
    exp.update(raw_experiments)
    storage_root = str(exp.get("storage_root") or "").strip()
    if not storage_root:
        raise BenchmarkError(
            BenchmarkCode.INVALID_PROFILE,
            "Каталог архива экспериментов storage_root не должен быть пустым",
        )
    chunk_bytes = _require_positive_int(exp.get("chunk_bytes"), "experiments.chunk_bytes")
    if chunk_bytes > 256 * 1024:
        raise BenchmarkError(
            BenchmarkCode.INVALID_PROFILE,
            "Размер порции experiments.chunk_bytes не может превышать 262144 байт",
        )
    experiments = {
        "storage_root": storage_root,
        "quota_bytes": _require_positive_int(exp.get("quota_bytes"), "experiments.quota_bytes"),
        "reserve_bytes": _require_nonnegative_int(exp.get("reserve_bytes"), "experiments.reserve_bytes"),
        "max_import_bytes": _require_positive_int(exp.get("max_import_bytes"), "experiments.max_import_bytes"),
        "max_total_runs": _require_nonnegative_int(exp.get("max_total_runs"), "experiments.max_total_runs"),
        "preparation_ttl_s": _require_finite_positive(exp.get("preparation_ttl_s"), "experiments.preparation_ttl_s"),
        "transfer_ttl_s": _require_finite_positive(exp.get("transfer_ttl_s"), "experiments.transfer_ttl_s"),
        "chunk_bytes": chunk_bytes,
        "estimated_bytes_per_attempt": _require_nonnegative_int(
            exp.get("estimated_bytes_per_attempt"), "experiments.estimated_bytes_per_attempt"
        ),
    }
    if experiments["reserve_bytes"] >= experiments["quota_bytes"]:
        raise BenchmarkError(
            BenchmarkCode.INVALID_PROFILE,
            "Резерв experiments.reserve_bytes должен быть меньше квоты experiments.quota_bytes",
        )
    result["experiments"] = experiments
    for key, value in experiments.items():
        result.setdefault(key, value)
    return result


def finite_or_none(value: Any) -> float | None:
    """Преобразует число в float, а NaN/Inf/None/нечисловое — в None."""
    if value is None:
        return None
    try:
        result = float(value)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(result):
        return None
    return result


def _clean_json_value(value: Any) -> Any:
    """Рекурсивно заменяет нечисловые float на None для строгого JSON."""
    if isinstance(value, dict):
        return {str(key): _clean_json_value(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_clean_json_value(item) for item in value]
    if isinstance(value, (float, np.floating)):
        return finite_or_none(value)
    if isinstance(value, (np.integer,)):
        return int(value)
    if isinstance(value, (np.bool_,)):
        return bool(value)
    return value


def _pose_to_dict(pose) -> dict:
    """Преобразует geometry_msgs/Pose в сериализуемый словарь."""
    return {
        "position": {
            "x": float(pose.position.x),
            "y": float(pose.position.y),
            "z": float(pose.position.z),
        },
        "orientation": {
            "x": float(pose.orientation.x),
            "y": float(pose.orientation.y),
            "z": float(pose.orientation.z),
            "w": float(pose.orientation.w),
        },
    }


def goal_to_dict(goal) -> dict:
    """Преобразует iiwa_msgs/PlanningGoal в сериализуемый словарь снимка."""
    result: dict[str, Any] = {
        "type": str(getattr(goal, "type", "")),
        "joints": [float(v) for v in getattr(goal, "joints", [])],
        "named_target": str(getattr(goal, "named_target", "")),
        "velocity_scaling": float(getattr(goal, "velocity_scaling", 0.0)),
        "acceleration_scaling": float(getattr(goal, "acceleration_scaling", 0.0)),
        "planning_attempts": int(getattr(goal, "planning_attempts", 0)),
        "planning_time": float(getattr(goal, "planning_time", 0.0)),
        "avoid_collisions": bool(getattr(goal, "avoid_collisions", False)),
        "use_path_constraints": bool(getattr(goal, "use_path_constraints", False)),
        "has_center": bool(getattr(goal, "has_center", False)),
        "has_intermediate": bool(getattr(goal, "has_intermediate", False)),
        "cartesian_poses_count": len(getattr(goal, "cartesian_poses", [])),
        "segments_count": len(getattr(goal, "segments", [])),
    }
    pose = getattr(goal, "pose", None)
    if pose is not None:
        result["pose"] = {
            "frame_id": str(getattr(getattr(pose, "header", None), "frame_id", "")),
            "pose": _pose_to_dict(pose.pose),
        }
    if getattr(goal, "has_center", False):
        result["center"] = _pose_to_dict(goal.center.pose)
    if getattr(goal, "has_intermediate", False):
        result["intermediate"] = _pose_to_dict(goal.intermediate.pose)
    return result


def build_allowed_collision_matrix(scene_msg):
    """Строит AllowedCollisionMatrix MoveIt из снимка Planning Scene."""
    from moveit.core.collision_detection import AllowedCollisionMatrix

    matrix_msg = getattr(scene_msg, "allowed_collision_matrix", None)
    if matrix_msg is None:
        return None
    names = [str(name) for name in getattr(matrix_msg, "entry_names", [])]
    if not names:
        return None
    matrix = AllowedCollisionMatrix(names, False)
    entry_values = list(getattr(matrix_msg, "entry_values", []))
    for row_index, row in enumerate(entry_values):
        if row_index >= len(names):
            break
        values = list(getattr(row, "enabled", []))
        for column_index, allowed in enumerate(values):
            if column_index < len(names) and bool(allowed):
                matrix.set_entry(names[row_index], names[column_index], True)
    return matrix


def scene_digest(scene_msg) -> str:
    """Возвращает SHA-256 сериализованного снимка Planning Scene."""
    import hashlib

    try:
        from rclpy.serialization import serialize_message

        data = serialize_message(scene_msg)
    except Exception:
        data = repr(scene_msg).encode("utf-8", errors="replace")
    return hashlib.sha256(data).hexdigest()


def scene_summary(scene_msg, revision: int, epoch: int, digest: str = "") -> dict:
    """Формирует компактное описание зафиксированной сцены для экспорта."""
    objects = list(getattr(getattr(scene_msg, "world", None), "collision_objects", []))
    object_ids = sorted(str(item.id) for item in objects)
    if not digest:
        digest = scene_digest(scene_msg)
    return {
        "robot_model_name": str(getattr(scene_msg, "robot_model_name", "")),
        "revision": int(revision),
        "epoch": int(epoch),
        "collision_object_ids": object_ids,
        "collision_object_count": len(object_ids),
        "scene_sha256": str(digest),
    }


def snapshot_to_dict(
    *,
    series_id: str,
    created_at: dict,
    group_name: str,
    pose_link: str,
    scene_msg,
    start_joints: Iterable[float],
    goal,
    moveit_version: str,
    ompl_version: str,
    selected_planners: list[dict],
    repeats: int,
    seeds: list[dict],
    planning_time_budget_s: float,
    timeout_s: float,
    velocity_scaling: float,
    acceleration_scaling: float,
    planning_attempts: int,
    smooth_ruckig: bool,
    discretization: dict,
    revision: int,
    epoch: int,
    digest: str = "",
) -> dict:
    """Собирает сериализуемый снимок задачи серии."""
    return {
        "series_id": str(series_id),
        "created_at": dict(created_at),
        "group_name": str(group_name),
        "pose_link": str(pose_link),
        "scene": scene_summary(scene_msg, revision, epoch, digest),
        "start_joints": [float(v) for v in start_joints],
        "goal": goal_to_dict(goal),
        "moveit_version": str(moveit_version),
        "ompl_version": str(ompl_version),
        "selected_planners": [
            {
                "id": str(item.get("id", "")),
                "pipeline": str(item.get("pipeline", "")),
                "planner_id": str(item.get("planner_id", "")),
                "plugin": str(item.get("plugin", "")),
                "version": str(item.get("version", "")),
                "algorithm_type": str(item.get("algorithm_type", "")),
                "available": bool(item.get("available", False)),
            }
            for item in selected_planners
        ],
        "repeats": int(repeats),
        "seeds": [
            {
                "name": str(item.get("name", "")),
                "joints": [float(v) for v in item.get("joints", [])],
            }
            for item in seeds
        ],
        "planning_time_budget_s": float(planning_time_budget_s),
        "timeout_s": float(timeout_s),
        "velocity_scaling": float(velocity_scaling),
        "acceleration_scaling": float(acceleration_scaling),
        "planning_attempts": int(planning_attempts),
        "smooth_ruckig": bool(smooth_ruckig),
        "discretization_step_s": float(discretization["step_s"]),
        "parametrization": str(discretization["parametrization"]),
        "jerk_method": str(discretization["jerk_method"]),
        "clearance_method": str(discretization["clearance_method"]),
        "revision": int(revision),
        "epoch": int(epoch),
    }


def parse_trajectory_samples(trajectory_msg) -> dict:
    """Разбирает RobotTrajectory в массивы времени, положений и производных."""
    joint_trajectory = getattr(trajectory_msg, "joint_trajectory", None)
    if joint_trajectory is None:
        raise BenchmarkError(
            BenchmarkCode.INVALID_TRAJECTORY,
            "В траектории отсутствует joint_trajectory",
        )
    names = [str(name) for name in getattr(joint_trajectory, "joint_names", [])]
    if not names:
        names = list(JOINT_NAMES)
    if len(names) != 7 or set(names) != set(JOINT_NAMES):
        raise BenchmarkError(
            BenchmarkCode.INVALID_TRAJECTORY,
            "Траектория должна содержать семь суставов joint1…joint7: " + ", ".join(names),
        )
    order = [names.index(name) for name in JOINT_NAMES]
    points = list(getattr(joint_trajectory, "points", []))
    if len(points) < 2:
        raise BenchmarkError(
            BenchmarkCode.INVALID_TRAJECTORY,
            "Для расчёта метрик траектория должна содержать минимум две точки",
        )
    times: list[float] = []
    positions: list[list[float]] = []
    velocities: list[list[float]] = []
    accelerations: list[list[float]] = []
    has_velocities = True
    has_accelerations = True
    for index, point in enumerate(points):
        raw_positions = list(point.positions)
        if len(raw_positions) != 7:
            raise BenchmarkError(
                BenchmarkCode.INVALID_TRAJECTORY,
                f"Точка {index} содержит {len(raw_positions)} положений вместо семи",
            )
        ordered_positions = [float(raw_positions[position]) for position in order]
        if not all(math.isfinite(value) for value in ordered_positions):
            raise BenchmarkError(
                BenchmarkCode.INVALID_TRAJECTORY,
                f"Точка {index} содержит нечисловое положение сустава",
            )
        raw_velocities = list(point.velocities)
        if len(raw_velocities) == 7:
            ordered_velocities = [float(raw_velocities[position]) for position in order]
            if not all(math.isfinite(value) for value in ordered_velocities):
                has_velocities = False
                ordered_velocities = [0.0] * 7
        else:
            has_velocities = False
            ordered_velocities = [0.0] * 7
        raw_accelerations = list(point.accelerations)
        if len(raw_accelerations) == 7:
            ordered_accelerations = [float(raw_accelerations[position]) for position in order]
            if not all(math.isfinite(value) for value in ordered_accelerations):
                has_accelerations = False
                ordered_accelerations = [0.0] * 7
        else:
            has_accelerations = False
            ordered_accelerations = [0.0] * 7
        time_value = float(point.time_from_start.sec) + float(point.time_from_start.nanosec) * 1e-9
        if not math.isfinite(time_value):
            raise BenchmarkError(
                BenchmarkCode.INVALID_TRAJECTORY,
                f"Точка {index} содержит нечисловую временную метку",
            )
        times.append(time_value)
        positions.append(ordered_positions)
        velocities.append(ordered_velocities)
        accelerations.append(ordered_accelerations)
    for index in range(1, len(times)):
        if times[index] <= times[index - 1]:
            raise BenchmarkError(
                BenchmarkCode.INVALID_TRAJECTORY,
                "Временные метки траектории должны строго возрастать",
            )
    return {
        "times": times,
        "positions": positions,
        "velocities": velocities,
        "accelerations": accelerations,
        "has_velocities": has_velocities,
        "has_accelerations": has_accelerations,
    }


def compute_trajectory_metrics(
    trajectory_msg,
    *,
    planning_time_s: float | None = None,
    clearance_m: float | None = None,
) -> dict:
    """Считает метрики нормализованной траектории; отсутствующие — None."""
    samples = parse_trajectory_samples(trajectory_msg)
    times = samples["times"]
    positions = samples["positions"]
    velocities = samples["velocities"]
    accelerations = samples["accelerations"]
    length = 0.0
    for index in range(len(positions) - 1):
        delta = np.array(positions[index + 1], dtype=float) - np.array(positions[index], dtype=float)
        length += float(np.linalg.norm(delta))
    duration = float(times[-1] - times[0])
    peak_velocity = None
    if samples["has_velocities"]:
        peak_velocity = max(
            (abs(float(value)) for row in velocities for value in row), default=0.0
        )
    peak_acceleration = None
    if samples["has_accelerations"]:
        peak_acceleration = max(
            (abs(float(value)) for row in accelerations for value in row), default=0.0
        )
    peak_jerk = None
    if samples["has_accelerations"]:
        peak_jerk = 0.0
        for index in range(len(times) - 1):
            dt = times[index + 1] - times[index]
            if dt <= 1e-12:
                continue
            for joint_index in range(7):
                jerk = abs(
                    accelerations[index + 1][joint_index] - accelerations[index][joint_index]
                ) / dt
                if jerk > peak_jerk:
                    peak_jerk = jerk
    return {
        "planning_time_s": finite_or_none(planning_time_s),
        "length_rad": finite_or_none(length),
        "duration_s": finite_or_none(duration),
        "peak_velocity_rad_s": finite_or_none(peak_velocity),
        "peak_acceleration_rad_s2": finite_or_none(peak_acceleration),
        "peak_jerk_rad_s3": finite_or_none(peak_jerk),
        "min_clearance_m": finite_or_none(clearance_m),
    }


def empty_metrics(planning_time_s: float | None = None) -> dict:
    """Формирует запись метрик без траектории: известные поля, остальные None."""
    return {
        "planning_time_s": finite_or_none(planning_time_s),
        "length_rad": None,
        "duration_s": None,
        "peak_velocity_rad_s": None,
        "peak_acceleration_rad_s2": None,
        "peak_jerk_rad_s3": None,
        "min_clearance_m": None,
    }


def metrics_present(metrics: dict) -> list[bool]:
    """Возвращает флаги наличия метрик в каноническом порядке."""
    return [metrics.get(key) is not None for key in METRIC_KEYS]


def missing_metrics(metrics: dict) -> list[str]:
    """Возвращает имена отсутствующих метрик в каноническом порядке."""
    return [key for key in METRIC_KEYS if metrics.get(key) is None]


def metrics_available(metrics: dict) -> bool:
    """Полный набор метрик траектории присутствует."""
    return all(metrics.get(key) is not None for key in METRIC_KEYS)


def make_run_record(
    *,
    series_id: str,
    index: int,
    planner: str,
    pipeline: str,
    planner_id: str,
    repeat: int,
    seed: str,
    outcome: str,
    code: str,
    message: str,
    timeout_s: float,
    metrics: dict,
    has_trajectory: bool,
    trajectory_waypoint_count: int = 0,
    revision: int = 0,
    epoch: int = 0,
) -> dict:
    """Собирает сериализуемую запись одного запуска серии."""
    record = {
        "series_id": str(series_id),
        "index": int(index),
        "planner": str(planner),
        "pipeline": str(pipeline),
        "planner_id": str(planner_id),
        "repeat": int(repeat),
        "seed": str(seed),
        "outcome": str(outcome),
        "code": str(code),
        "message": str(message),
        "success": outcome == BenchmarkCode.OUTCOME_SUCCESS,
        "timed_out": outcome == BenchmarkCode.OUTCOME_TIMEOUT,
        "cancelled": outcome == BenchmarkCode.OUTCOME_CANCELLED,
        "timeout_s": float(timeout_s),
        "has_metrics": metrics_available(metrics),
        "missing_metrics": missing_metrics(metrics),
        "has_trajectory": bool(has_trajectory),
        "trajectory_waypoint_count": int(trajectory_waypoint_count),
        "revision": int(revision),
        "epoch": int(epoch),
    }
    for key in METRIC_KEYS:
        record[key] = finite_or_none(metrics.get(key))
    return record


def _metric_stats(values: list[float | None]) -> dict:
    """Вычисляет сводную статистику метрики без замены отсутствий нулями."""
    valid = [float(value) for value in values if value is not None and math.isfinite(float(value))]
    if not valid:
        return {
            "available": False,
            "count": 0,
            "mean": None,
            "min": None,
            "max": None,
        }
    return {
        "available": True,
        "count": len(valid),
        "mean": sum(valid) / len(valid),
        "min": min(valid),
        "max": max(valid),
    }


def _summary_block(runs: list[dict]) -> dict:
    """Строит блок счётчиков, доли успеха и статистик по успешным запускам."""
    outcomes = {
        BenchmarkCode.OUTCOME_SUCCESS: 0,
        BenchmarkCode.OUTCOME_FAILED: 0,
        BenchmarkCode.OUTCOME_TIMEOUT: 0,
        BenchmarkCode.OUTCOME_CANCELLED: 0,
    }
    for run in runs:
        outcome = str(run.get("outcome", ""))
        outcomes[outcome] = outcomes.get(outcome, 0) + 1
    total = len(runs)
    success_count = outcomes.get(BenchmarkCode.OUTCOME_SUCCESS, 0)
    successes = [
        run for run in runs if str(run.get("outcome", "")) == BenchmarkCode.OUTCOME_SUCCESS
    ]
    metrics = {
        key: _metric_stats([run.get(key) for run in successes])
        for key in METRIC_KEYS
    }
    return {
        "total_runs": total,
        "success_count": success_count,
        "failure_count": outcomes.get(BenchmarkCode.OUTCOME_FAILED, 0),
        "timeout_count": outcomes.get(BenchmarkCode.OUTCOME_TIMEOUT, 0),
        "cancelled_count": outcomes.get(BenchmarkCode.OUTCOME_CANCELLED, 0),
        "success_rate": success_count / total if total > 0 else 0.0,
        "outcomes": outcomes,
        "metric_scope": "successful_runs",
        "metrics": metrics,
    }


def summarize_runs(runs: list[dict]) -> dict:
    """Строит сводку серии, воспроизводимую из отдельных записей запусков."""
    summary = _summary_block(runs)
    planner_order: list[str] = []
    grouped: dict[str, list[dict]] = {}
    for run in runs:
        planner = str(run.get("planner", ""))
        if planner not in grouped:
            grouped[planner] = []
            planner_order.append(planner)
        grouped[planner].append(run)
    summary["planners"] = []
    for planner in planner_order:
        block = _summary_block(grouped[planner])
        planner_summary = {
            "planner": planner,
            "total_runs": block["total_runs"],
            "success_count": block["success_count"],
            "failure_count": block["failure_count"],
            "timeout_count": block["timeout_count"],
            "cancelled_count": block["cancelled_count"],
            "success_rate": block["success_rate"],
            "outcomes": block["outcomes"],
            "metric_scope": block["metric_scope"],
            "metrics": block["metrics"],
        }
        summary["planners"].append(planner_summary)
    return summary


def discretization_metadata(
    *,
    step_s: float,
    parametrization: str,
    jerk_method: str,
    clearance_method: str,
    clearance_group: str,
    velocity_scaling: float,
    acceleration_scaling: float,
    uniform_discretization: bool = True,
    path_tolerance_rad: float | None = None,
) -> dict:
    """Формирует явные параметры дискретизации и параметризации экспорта."""
    result = {
        "step_s": float(step_s),
        "uniform": bool(uniform_discretization),
        "parametrization": str(parametrization),
        "jerk_method": str(jerk_method),
        "clearance_method": str(clearance_method),
        "clearance_group": str(clearance_group),
        "velocity_scaling": float(velocity_scaling),
        "acceleration_scaling": float(acceleration_scaling),
        "units": dict(METRIC_UNITS),
    }
    if path_tolerance_rad is not None:
        result["path_tolerance_rad"] = float(path_tolerance_rad)
    return result


def make_series_payload(
    *,
    series_id: str,
    created_at: dict,
    snapshot: dict,
    runs: list[dict],
    discretization: dict,
) -> dict:
    """Собирает полную сериализуемую серию с сырыми прогонами и сводкой."""
    # Версии каждого запуска берутся только из самой записи запуска:
    # подстановка пары заголовка серии скрыла бы последующее изменение сцены.
    normalized_runs = [dict(run) for run in runs]
    payload = {
        "schema": "iiwa-planner-benchmark-v1",
        "series_id": str(series_id),
        "created_at": dict(created_at),
        "snapshot": snapshot,
        "units": dict(METRIC_UNITS),
        "discretization": dict(discretization),
        "runs": normalized_runs,
        "summary": summarize_runs(normalized_runs),
    }
    return _clean_json_value(payload)


def export_json(series: dict) -> str:
    """Экспортирует серию в строгий JSON; отсутствующие метрики — null."""
    cleaned = _clean_json_value(series)
    return json.dumps(cleaned, ensure_ascii=False, indent=2, allow_nan=False) + "\n"


def _format_cell(value: Any) -> str:
    """Форматирует значение ячейки CSV; отсутствие — пустая строка."""
    if value is None:
        return ""
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, (int, np.integer)):
        return str(int(value))
    if isinstance(value, (float, np.floating)):
        number = finite_or_none(value)
        return "" if number is None else repr(float(number))
    return str(value)


def export_csv(series: dict) -> str:
    """Экспортирует ту же серию в CSV; отсутствующие метрики — пустые ячейки."""
    cleaned = _clean_json_value(series)
    summary = cleaned.get("summary", {})
    snapshot = cleaned.get("snapshot", {})
    units_text = json.dumps(cleaned.get("units", {}), ensure_ascii=False, sort_keys=True)
    discretization = cleaned.get("discretization", {})
    summary_text = json.dumps(summary, ensure_ascii=False, sort_keys=True, allow_nan=False)
    buffer = io.StringIO()
    writer = csv.writer(buffer, lineterminator="\n")
    writer.writerow(CSV_COLUMNS)
    for run in cleaned.get("runs", []):
        row = {
            "series_id": run.get("series_id", cleaned.get("series_id", "")),
            "index": run.get("index", ""),
            "planner": run.get("planner", ""),
            "pipeline": run.get("pipeline", ""),
            "planner_id": run.get("planner_id", ""),
            "repeat": run.get("repeat", ""),
            "seed": run.get("seed", ""),
            "outcome": run.get("outcome", ""),
            "code": run.get("code", ""),
            "message": run.get("message", ""),
            "success": run.get("success", False),
            "timed_out": run.get("timed_out", False),
            "cancelled": run.get("cancelled", False),
            "has_metrics": run.get("has_metrics", False),
            "missing_metrics": json.dumps(
                run.get("missing_metrics", []), ensure_ascii=False, sort_keys=True
            ),
            "units": units_text,
            "discretization_step_s": discretization.get("step_s", ""),
            "parametrization": discretization.get("parametrization", ""),
            "revision": run.get("revision", snapshot.get("revision", "")),
            "epoch": run.get("epoch", snapshot.get("epoch", "")),
            "repeats": snapshot.get("repeats", ""),
            "moveit_version": snapshot.get("moveit_version", ""),
            "ompl_version": snapshot.get("ompl_version", ""),
            "summary_json": summary_text,
        }
        for key in METRIC_KEYS:
            row[key] = run.get(key)
        writer.writerow([_format_cell(row.get(column)) for column in CSV_COLUMNS])
    return buffer.getvalue()

