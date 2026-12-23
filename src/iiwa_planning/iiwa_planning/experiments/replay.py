"""Обособленный повторный показ сохранённой траектории в RViz.

Показ использует отдельную тему ``/planning/benchmark/replay`` и маркеры TCP,
не перепланирует, не исполняет движение, не изменяет архив и список
захваченных предпросмотров. Сообщение об отправке не смешивается с
подтверждением отображения в RViz.
"""

from __future__ import annotations

import copy
import hashlib
import math
import time
from typing import Any, Optional

from .contracts import ExperimentError


REPLAY_TOPIC = "/planning/benchmark/replay"
TCP_MARKER_TOPIC = "/planning/benchmark/replay/tcp"
SUPPORTED_VERSIONS = ("raw", "normalized")
REPLAY_MODES = ("display", "replay")


def _duration_seconds(value: Any) -> Optional[float]:
    if value is None:
        return None
    if isinstance(value, dict):
        if "sec" in value or "nanosec" in value:
            return float(value.get("sec", 0)) + float(value.get("nanosec", 0)) * 1e-9
        if "seconds" in value or "nanoseconds" in value:
            return float(value.get("seconds", 0)) + float(value.get("nanoseconds", 0)) * 1e-9
        return None
    if hasattr(value, "sec"):
        return float(value.sec) + float(getattr(value, "nanosec", 0)) * 1e-9
    if hasattr(value, "seconds"):
        return float(value.seconds) + float(getattr(value, "nanoseconds", 0)) * 1e-9
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def _set_duration(value: Any, seconds: float) -> Any:
    seconds = max(0.0, float(seconds))
    sec = int(math.floor(seconds + 1e-12))
    nanosec = int(round((seconds - sec) * 1e9))
    if nanosec >= 1_000_000_000:
        sec += 1
        nanosec -= 1_000_000_000
    if isinstance(value, dict):
        result = dict(value)
        if "sec" in result or "nanosec" in result:
            result["sec"] = sec
            result["nanosec"] = nanosec
        elif "seconds" in result or "nanoseconds" in result:
            result["seconds"] = sec
            result["nanoseconds"] = nanosec
        else:
            result["sec"] = sec
            result["nanosec"] = nanosec
        return result
    if hasattr(value, "sec"):
        value.sec = sec
        value.nanosec = nanosec
        return value
    if hasattr(value, "seconds"):
        value.seconds = sec
        value.nanoseconds = nanosec
        return value
    return float(seconds)


def trajectory_duration(trajectory: Any) -> Optional[float]:
    """Возвращает длительность по последней временной метке, если она есть."""
    if trajectory is None:
        return None
    if isinstance(trajectory, dict):
        if "points" in trajectory:
            points = trajectory.get("points") or []
            if not points:
                return None
            last = points[-1]
            for key in ("time_from_start", "time", "t", "time_s"):
                if key in last:
                    return _duration_seconds(last[key])
            return None
        joint_trajectory = trajectory.get("joint_trajectory") or trajectory
        points = joint_trajectory.get("points") or []
        if not points:
            return None
        last = points[-1]
        if isinstance(last, dict):
            for key in ("time_from_start", "time", "t", "time_s"):
                if key in last:
                    return _duration_seconds(last[key])
        else:
            for key in ("time_from_start", "time", "t"):
                if hasattr(last, key):
                    return _duration_seconds(getattr(last, key))
        return None
    joint_trajectory = getattr(trajectory, "joint_trajectory", None)
    if joint_trajectory is None:
        return None
    points = list(getattr(joint_trajectory, "points", []) or [])
    if not points:
        return None
    last = points[-1]
    for key in ("time_from_start", "time", "time_from_start_s"):
        if hasattr(last, key):
            value = _duration_seconds(getattr(last, key))
            if value is not None:
                return value
    return None


def _scaled_trajectory(trajectory: Any, speed_factor: float) -> Any:
    """Копирует сообщение и масштабирует интервалы времени анимации."""
    copy_message = copy.deepcopy(trajectory)
    scale = 1.0 / float(speed_factor)
    if isinstance(copy_message, dict):
        container = copy_message
        points = None
        if "joint_trajectory" in copy_message and isinstance(copy_message["joint_trajectory"], dict):
            container = copy_message["joint_trajectory"]
            points = container.get("points")
        elif "points" in copy_message:
            points = container.get("points")
        if points is not None:
            for point in points:
                for key in ("time_from_start", "time", "t", "time_s"):
                    if isinstance(point, dict) and key in point:
                        duration = _duration_seconds(point[key])
                        if duration is not None:
                            point[key] = _set_duration(point[key], duration * scale)
                        break
        return copy_message
    joint_trajectory = getattr(copy_message, "joint_trajectory", None)
    if joint_trajectory is not None:
        for point in list(getattr(joint_trajectory, "points", []) or []):
            if hasattr(point, "time_from_start"):
                duration = _duration_seconds(point.time_from_start)
                if duration is not None:
                    _set_duration(point.time_from_start, duration * scale)
    return copy_message


def _extract_version_trajectory(run: dict, version: str) -> Any:
    """Достаёт выбранную версию из записи попытки без подмены другой версией."""
    trajectories = run.get("trajectories") or run.get("trajectory_versions")
    if isinstance(trajectories, dict) and version in trajectories:
        return trajectories[version]
    artifacts = run.get("artifacts") or {}
    if isinstance(artifacts, dict) and version in artifacts:
        return artifacts[version]
    direct_key = "raw_trajectory" if version == "raw" else "normalized_trajectory"
    if direct_key in run:
        return run[direct_key]
    if "raw" in run and version == "raw":
        return run["raw"]
    if "normalized" in run and version == "normalized":
        return run["normalized"]
    # Совместимость только для старых записей без явных версий.
    if version == "normalized" and run.get("trajectory") is not None and not any(key in run for key in ("raw", "raw_trajectory", "normalized", "normalized_trajectory", "trajectories")):
        return run["trajectory"]
    return None


def _scene_fingerprint(scene: Any) -> Optional[str]:
    if not scene:
        return None
    if isinstance(scene, dict):
        geometry_keys = (
            "objects",
            "attached_objects",
            "allowed_collision_matrix",
            "transforms",
            "robot_model_name",
            "has_octomap",
        )
        if any(key in scene for key in geometry_keys):
            geometry = {key: scene.get(key) for key in geometry_keys}
            return hashlib.sha256(
                __import__("json")
                .dumps(geometry, ensure_ascii=False, sort_keys=True, default=str)
                .encode("utf-8")
            ).hexdigest()
        for key in ("sha256", "scene_sha256", "checksum", "fingerprint"):
            if scene.get(key):
                return str(scene[key])
        return hashlib.sha256(
            __import__("json").dumps(scene, ensure_ascii=False, sort_keys=True, default=str).encode("utf-8")
        ).hexdigest()
    if isinstance(scene, str):
        return scene
    return None


def prepare_replay(
    run: dict,
    *,
    version: str = "raw",
    speed_factor: float = 1.0,
    repeat: bool = False,
    show_tcp: bool = False,
    topic: str = REPLAY_TOPIC,
    marker_topic: str = TCP_MARKER_TOPIC,
    current_scene: Optional[dict] = None,
    current_model: Optional[str] = None,
    run_scene: Optional[dict] = None,
    run_model: Optional[str] = None,
    already_sent: bool = False,
) -> dict:
    """Готовит отдельный показ версии ``raw`` или ``normalized`` в RViz.

    Время анимации масштабируется обратно скорости: 0,5 даёт удвоенную
    длительность. Отправка не считается подтверждением отображения.
    """
    version_name = str(version or "").strip().lower()
    if version_name not in SUPPORTED_VERSIONS:
        raise ExperimentError(
            "VERSION_NOT_AVAILABLE",
            f"Версия траектории '{version}' не поддерживается: доступны raw и normalized",
            "version",
        )
    speed = float(speed_factor)
    if not math.isfinite(speed) or speed <= 0.0:
        raise ExperimentError("INVALID_SPEED", "Скорость анимации должна быть положительным конечным числом", "speed_factor")
    trajectory = _extract_version_trajectory(run, version_name)
    if trajectory is None:
        raise ExperimentError(
            "VERSION_NOT_AVAILABLE",
            f"Сохранённая версия '{version_name}' недоступна для показа; автоматическая подмена запрещена",
            "version",
        )
    run_model_id = run_model or run.get("robot_model") or (run.get("snapshot") or {}).get("robot_model")
    current_model_id = current_model
    if run_model_id and current_model_id and str(run_model_id) != str(current_model_id):
        raise ExperimentError(
            "MODEL_INCOMPATIBLE",
            f"Модель робота сцены '{current_model_id}' несовместима с моделью попытки '{run_model_id}'",
            "robot_model",
        )
    before_duration = trajectory_duration(trajectory)
    if before_duration is None:
        raise ExperimentError(
            "TIME_SCALE_UNAVAILABLE",
            "У выбранной траектории нет временной шкалы: временной показ недоступен",
            "version",
        )
    scaled = _scaled_trajectory(trajectory, speed)
    animation_duration = (before_duration / speed) if before_duration is not None else None
    warnings = []
    scene_for_run = run_scene if run_scene is not None else run.get("scene")
    fingerprints_run = _scene_fingerprint(scene_for_run)
    fingerprints_current = _scene_fingerprint(current_scene) if current_scene is not None else None
    scene_matches = None
    if fingerprints_run is not None or fingerprints_current is not None:
        scene_matches = bool(fingerprints_run is not None and fingerprints_current is not None and fingerprints_run == fingerprints_current)
        if not scene_matches:
            warnings.append(
                {
                    "code": "SCENE_MISMATCH",
                    "message": "Текущая сцена отличается от сцены сохранённой попытки: показ носит справочный характер",
                    "run_scene_sha256": fingerprints_run,
                    "current_scene_sha256": fingerprints_current,
                }
            )
    now = time.time()
    return {
        "schema_version": "1",
        "topic": str(topic),
        "marker_topic": str(marker_topic) if show_tcp else None,
        "markers": {
            "tcp": bool(show_tcp),
            "topic": str(marker_topic),
            "frame_id": str(run.get("frame_id") or "world"),
        },
        "version": version_name,
        "speed_factor": speed,
        "repeat": bool(repeat),
        "trajectory": scaled,
        "original_duration_s": before_duration,
        "animation_duration_s": animation_duration,
        "time_scale": 1.0 / speed,
        "scene_matches": scene_matches,
        "warnings": warnings,
        "archive_unchanged": True,
        "capture_list_unchanged": True,
        "no_replanning": True,
        "no_execution": True,
        "sent": bool(already_sent),
        "sent_at": now if already_sent else None,
        "confirmed": None,
        "confirmed_at": None,
        "confirmation_expected": False,
        "confirmation_note": (
            "Сообщение только отправляется в отдельную тему RViz; подтверждение "
            "фактического отображения интерфейсом не гарантируется."
        ),
        "capture_registration_created": False,
    }


def mark_replay_sent(payload: dict, *, sent: bool = True, now: Optional[float] = None) -> dict:
    """Отмечает факт отправки, не выставляя ложное подтверждение показа."""
    result = copy.deepcopy(payload)
    result["sent"] = bool(sent)
    result["sent_at"] = float(now if now is not None else time.time()) if sent else None
    result["confirmed"] = None
    result["confirmation_expected"] = False
    return result


def confirm_replay(payload: dict, *, confirmed: bool, now: Optional[float] = None, source: str = "rviz") -> dict:
    """Фиксирует отдельное внешнее подтверждение просмотра, если оно есть."""
    result = copy.deepcopy(payload)
    if confirmed and not result.get("sent"):
        raise ExperimentError("REPLAY_NOT_SENT", "Нельзя подтвердить показ до отправки сообщения")
    result["confirmed"] = bool(confirmed)
    result["confirmed_at"] = float(now if now is not None else time.time()) if confirmed else None
    result["confirmation_source"] = str(source)
    return result


__all__ = [
    "REPLAY_TOPIC",
    "TCP_MARKER_TOPIC",
    "SUPPORTED_VERSIONS",
    "trajectory_duration",
    "prepare_replay",
    "mark_replay_sent",
    "confirm_replay",
]
