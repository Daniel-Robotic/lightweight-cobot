"""Библиотека подтверждённых снимков сцены, паспорт и повтор опыта.

Снимок содержит полный паспорт условий и ссылки на неизменяемые ресурсы.
Загрузка снимка создаёт локальную копию данных и никогда не изменяет живую
сцену. Версии библиотеки неизменяемы; отсутствующая геометрия явно
перечисляется и блокирует точный повтор.
"""

from __future__ import annotations

import base64
import copy
import hashlib
import json
import math
import os
import platform
import time
import uuid
from pathlib import Path
from typing import Any, Optional

from .contracts import (
    Case,
    ExperimentError,
    ExperimentRequest,
    PreparedPlan,
    canonical_json,
    sha256_value,
)
from .plan import _normalize_profile, _planner_version, _registry_entry, prepare
from .store import ExperimentStore, ExperimentStoreError


PASSPORT_SCHEMA = "iiwa-experiment-passport-v1"


def _now_utc() -> dict:
    """Текущее время UTC в секундах и наносекундах."""
    import datetime

    now = datetime.datetime.now(datetime.timezone.utc).timestamp()
    sec = int(math.floor(now))
    nanosec = int(round((now - sec) * 1e9))
    if nanosec >= 1_000_000_000:
        sec += 1
        nanosec -= 1_000_000_000
    return {"sec": sec, "nanosec": nanosec, "unix_s": now, "iso": datetime.datetime.fromtimestamp(now, datetime.timezone.utc).isoformat()}


def _serialize_ros_message(message: Any) -> bytes:
    """Сериализует ROS 2 сообщение в CDR без изменения исходного объекта."""
    try:
        from rclpy.serialization import serialize_message

        return bytes(serialize_message(message))
    except Exception:
        return canonical_json(_message_to_dict(message)).encode("utf-8")


def _message_to_dict(value: Any) -> Any:
    """Безопасное преобразование ROS-сообщения или обычного значения в словарь."""
    if value is None or isinstance(value, (str, int, float, bool)):
        return value
    if isinstance(value, dict):
        return {str(k): _message_to_dict(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_message_to_dict(item) for item in value]
    if hasattr(value, "get_fields_and_field_types"):
        result = {}
        for field_name in value.get_fields_and_field_types():
            try:
                result[field_name] = _message_to_dict(getattr(value, field_name))
            except Exception:
                result[field_name] = None
        return result
    try:
        return {key: _message_to_dict(item) for key, item in value.items()}
    except Exception:
        return str(value)


def _coerce_int(value: Any, default: int = 0) -> int:
    """Приводит целочисленное поле ROS (int или байт) к int без исключений."""
    if isinstance(value, (bytes, bytearray)):
        return int(value[0]) if value else default
    if isinstance(value, bool):
        return int(value)
    try:
        return int(value)
    except (TypeError, ValueError):
        return default


def scene_objects_summary(scene_msg: Any) -> dict:
    """Извлекает объекты, привязки и матрицу разрешённых столкновений."""
    world = getattr(scene_msg, "world", None)
    objects = []
    for item in getattr(world, "collision_objects", []) or []:
        objects.append(
            {
                "id": str(getattr(item, "id", "")),
                "operation": _coerce_int(getattr(item, "operation", 0)),
                "frame_id": str(getattr(getattr(item, "header", None), "frame_id", "")),
                "shape_type": str(getattr(getattr(item, "primitives", None) and item.primitives[0], "type", "") if getattr(item, "primitives", None) else ""),
                "pose": _message_to_dict(getattr(item, "pose", None)),
                "meshes": [str(getattr(res, "filename", "")) for res in (getattr(item, "meshes", []) or [])],
                "planes": len(getattr(item, "planes", []) or []),
                "subframes": _message_to_dict(getattr(item, "subframe_names", [])),
            }
        )
    octomap = getattr(world, "octomap", None)
    robot_state = getattr(scene_msg, "robot_state", None)
    attached = []
    for item in getattr(robot_state, "attached_collision_objects", []) or []:
        attached.append(
            {
                "link_name": str(getattr(item, "link_name", "")),
                "object_id": str(getattr(getattr(item, "object", None), "id", "")),
                "pose": _message_to_dict(getattr(item, "object", None) and getattr(item.object, "pose", None)),
            }
        )
    acm = getattr(scene_msg, "allowed_collision_matrix", None)
    acm_summary = {
        "entry_names": [str(name) for name in getattr(acm, "entry_names", [])] if acm is not None else [],
        "default_entry_names": [str(name) for name in getattr(acm, "default_entry_names", [])] if acm is not None else [],
        "default_entry_values": [
            bool(_coerce_int(v)) for v in getattr(acm, "default_entry_values", [])
        ] if acm is not None else [],
        "entry_count": len(getattr(acm, "entry_values", []) or []) if acm is not None else 0,
    }
    transforms = getattr(scene_msg, "transforms", None)
    return {
        "objects": objects,
        "attached_objects": attached,
        "allowed_collision_matrix": acm_summary,
        "transforms": _message_to_dict(transforms),
        "has_octomap": bool(getattr(octomap, "data", b"") if octomap is not None else False),
        "robot_model_name": str(getattr(scene_msg, "robot_model_name", "")),
        "robot_state": _message_to_dict(robot_state),
    }


def capture_snapshot(
    *,
    scene_msg: Any = None,
    scene_cdr: Optional[bytes] = None,
    request: Optional[dict] = None,
    effective_parameters: Optional[dict] = None,
    revision: int = 0,
    epoch: int = 0,
    robot_model: Optional[dict] = None,
    geometry_resources: Optional[list[dict]] = None,
    tool: Optional[dict] = None,
    tcp: Optional[str] = None,
    payload: Optional[dict] = None,
    joint_limits: Optional[dict] = None,
    adapters: Optional[dict] = None,
    algorithm_settings: Optional[dict] = None,
    versions: Optional[dict] = None,
    environment: Optional[dict] = None,
    profile_id: str = "",
    metric_version: str = "1",
    created_at: Optional[dict] = None,
) -> dict:
    """Формирует полный паспорт подтверждённого снимка с контрольными суммами."""
    if scene_cdr is None:
        scene_cdr = _serialize_ros_message(scene_msg) if scene_msg is not None else b""
    scene_digest = hashlib.sha256(bytes(scene_cdr)).hexdigest()
    resources = []
    missing = []
    for item in geometry_resources or []:
        if not isinstance(item, dict):
            continue
        uri = str(item.get("uri") or item.get("filename") or "")
        checksum = item.get("sha256") or item.get("checksum")
        available = bool(item.get("available", True))
        if uri.startswith("file://"):
            local = Path(uri[7:])
            available = local.is_file()
        if not available:
            missing.append(uri or str(item.get("name") or "неизвестный ресурс"))
            checksum = None
        resources.append(
            {
                "name": str(item.get("name") or uri),
                "uri": uri,
                "sha256": str(checksum) if checksum else None,
                "available": available,
                "missing_reason": str(item.get("reason") or ("" if available else "файл геометрии недоступен")),
            }
        )
    robot = copy.deepcopy(robot_model or {})
    if "urdf" in robot and robot.get("urdf") and not robot.get("urdf_sha256"):
        robot["urdf_sha256"] = hashlib.sha256(str(robot["urdf"]).encode("utf-8")).hexdigest()
    if "srdf" in robot and robot.get("srdf") and not robot.get("srdf_sha256"):
        robot["srdf_sha256"] = hashlib.sha256(str(robot["srdf"]).encode("utf-8")).hexdigest()
    env = copy.deepcopy(environment or {})
    env.setdefault("os", platform.platform())
    env.setdefault("python", platform.python_version())
    env.setdefault("cpu_count", os.cpu_count())
    env.setdefault("threads", os.cpu_count())
    scene_summary = scene_objects_summary(scene_msg) if scene_msg is not None else {}
    created = created_at or _now_utc()
    passport = {
        "schema": PASSPORT_SCHEMA,
        "created_at": created,
        "request": copy.deepcopy(request or {}),
        "effective_parameters": copy.deepcopy(effective_parameters or {}),
        "scene": {
            "revision": int(revision),
            "epoch": int(epoch),
            "sha256": scene_digest,
            "planning_scene_cdr_base64": base64.b64encode(bytes(scene_cdr)).decode("ascii"),
            "planning_scene_cdr_size": len(scene_cdr),
            "objects": scene_summary.get("objects", []),
            "attached_objects": scene_summary.get("attached_objects", []),
            "allowed_collision_matrix": scene_summary.get("allowed_collision_matrix", {}),
            "transforms": scene_summary.get("transforms", {}),
            "robot_model_name": scene_summary.get("robot_model_name", ""),
            "robot_state": scene_summary.get("robot_state", {}),
            "has_octomap": scene_summary.get("has_octomap", False),
        },
        "robot": robot,
        "geometry_resources": resources,
        "missing_resources": missing,
        "complete": not missing,
        "tool": copy.deepcopy(tool or {}),
        "tcp": str(tcp or ""),
        "payload": copy.deepcopy(payload or {}),
        "joint_limits": copy.deepcopy(joint_limits or {}),
        "adapters": copy.deepcopy(adapters or {}),
        "algorithm_settings": copy.deepcopy(algorithm_settings or {}),
        "versions": copy.deepcopy(versions or {}),
        "environment": env,
        "profile_id": str(profile_id or ""),
        "metric_version": str(metric_version or "1"),
        "control_parameters": {},
        "analysis_thresholds": {},
    }
    passport["checksum"] = sha256_value(
        {k: v for k, v in passport.items() if k != "checksum"}
    )
    return passport


def decode_scene_cdr(snapshot: dict) -> bytes:
    """Возвращает копию CDR снимка для локального контекста."""
    if not isinstance(snapshot, dict):
        raise ExperimentError("INVALID_SNAPSHOT", "Снимок сцены должен быть объектом")
    scene = snapshot.get("scene", snapshot)
    encoded = scene.get("planning_scene_cdr_base64") if isinstance(scene, dict) else None
    if not encoded:
        return b""
    try:
        return base64.b64decode(str(encoded).encode("ascii"))
    except Exception as exc:
        raise ExperimentError("INVALID_SNAPSHOT", "Повреждённые данные Planning Scene в снимке") from exc


def missing_snapshot_resources(snapshot: dict) -> list[str]:
    """Возвращает перечень отсутствующих зависимостей снимка."""
    if not isinstance(snapshot, dict):
        return ["снимок отсутствует"]
    missing = []
    for item in snapshot.get("geometry_resources", []) or []:
        if isinstance(item, dict):
            if not item.get("available", True):
                missing.append(str(item.get("uri") or item.get("name") or "геометрия"))
            elif str(item.get("uri") or "").startswith("file://"):
                path = Path(str(item["uri"])[7:])
                if not path.is_file():
                    missing.append(str(item.get("uri") or item.get("name")))
    for item in snapshot.get("missing_resources", []) or []:
        text = str(item)
        if text not in missing:
            missing.append(text)
    for item in (snapshot.get("robot") or {}).get("geometry_resources", []) or []:
        if isinstance(item, dict) and not item.get("available", True):
            text = str(item.get("uri") or item.get("name") or "геометрия")
            if text not in missing:
                missing.append(text)
    return missing


class SnapshotLibrary:
    """Неизменяемая библиотека подтверждённых сцен с версиями."""

    def __init__(self, store: Optional[ExperimentStore] = None):
        self.store = store
        self._scenes: dict[str, dict] = {}
        self._versions: dict[tuple[str, str], dict] = {}
        if store is not None:
            self._load_from_store()

    def _load_from_store(self) -> None:
        for item in self.store.list_snapshots():
            data = item.get("data") or {}
            scene_id = str(data.get("scene_id") or item.get("snapshot_id") or "")
            version = str(data.get("version") or item.get("version") or "")
            if not scene_id or not version:
                continue
            scene = self._scenes.setdefault(
                scene_id,
                {
                    "scene_id": scene_id,
                    "name": str(data.get("name") or ""),
                    "description": str(data.get("description") or ""),
                    "created_at": item.get("created_at"),
                    "versions": [],
                },
            )
            entry = {
                "scene_id": scene_id,
                "version": version,
                "snapshot_id": item["snapshot_id"],
                "name": scene["name"],
                "description": scene["description"],
                "created_at": item.get("created_at"),
                "sha256": item.get("sha256"),
                "complete": bool(item.get("complete", not item.get("missing"))),
                "missing": list(item.get("missing") or []),
                "snapshot": copy.deepcopy(data.get("snapshot") or data),
            }
            scene["versions"].append(version)
            self._versions[(scene_id, version)] = entry

    def list_scenes(self) -> list[dict]:
        """Список сохранённых сцен; начальная библиотека пуста."""
        result = []
        for scene in sorted(self._scenes.values(), key=lambda item: (item.get("created_at") or 0, item["scene_id"])):
            result.append(
                {
                    "scene_id": scene["scene_id"],
                    "name": scene["name"],
                    "description": scene["description"],
                    "created_at": scene["created_at"],
                    "versions": [
                        self._version_summary(self._versions[(scene["scene_id"], version)])
                        for version in scene["versions"]
                    ],
                }
            )
        return result

    def list_versions(self) -> list[dict]:
        """Плоский список версий для селекторов."""
        return [
            self._version_summary(item)
            for item in sorted(
                self._versions.values(),
                key=lambda value: (value.get("created_at") or 0, value["scene_id"], value["version"]),
            )
        ]

    def _version_summary(self, entry: dict) -> dict:
        return {
            "scene_id": entry["scene_id"],
            "version": entry["version"],
            "snapshot_id": entry["snapshot_id"],
            "name": entry["name"],
            "description": entry["description"],
            "created_at": entry["created_at"],
            "sha256": entry.get("sha256"),
            "complete": entry.get("complete", True),
            "missing": list(entry.get("missing") or []),
            "missing_resources": missing_snapshot_resources(entry.get("snapshot") or {}),
        }

    def save_scene(self, name: str, description: str, snapshot: dict, *, scene_id: Optional[str] = None) -> dict:
        """Сохраняет подтверждённый снимок под именем с описанием и версией 1."""
        scene_name = str(name or "").strip()
        if not scene_name:
            raise ExperimentError("INVALID_SCENE_NAME", "Имя сцены не должно быть пустым", "name")
        if not isinstance(snapshot, dict) or not snapshot.get("scene"):
            raise ExperimentError("INVALID_SNAPSHOT", "Для сохранения требуется подтверждённый снимок сцены", "snapshot")
        identifier = str(scene_id or f"scene_{uuid.uuid4().hex[:12]}")
        if identifier in self._scenes:
            raise ExperimentError("SCENE_EXISTS", f"Сцена '{identifier}' уже существует", "scene_id")
        return self._add_scene_version(identifier, scene_name, str(description or ""), snapshot, "v1")

    def create_version(self, scene_id: str, snapshot: dict, *, description: str = "") -> dict:
        """Создаёт новую неизменяемую версию, не затрагивая предыдущие."""
        if scene_id not in self._scenes:
            raise ExperimentError("SCENE_NOT_FOUND", f"Сцена '{scene_id}' не найдена", "scene_id")
        if not isinstance(snapshot, dict) or not snapshot.get("scene"):
            raise ExperimentError("INVALID_SNAPSHOT", "Требуется подтверждённый снимок сцены", "snapshot")
        scene = self._scenes[scene_id]
        version = f"v{len(scene['versions']) + 1}"
        if description:
            # Описание сцены сохраняется, но старые версии не переписываются.
            scene["description"] = scene.get("description", "")
        return self._add_scene_version(scene_id, scene["name"], str(description or scene.get("description", "")), snapshot, version)

    def _add_scene_version(self, scene_id: str, name: str, description: str, snapshot: dict, version: str) -> dict:
        frozen = copy.deepcopy(snapshot)
        if self.store is not None:
            snapshot_id = f"{scene_id}:{version}"
            frozen.setdefault("scene_id", scene_id)
            frozen["version"] = version
            frozen["name"] = name
            frozen["description"] = description
            data = {
                "scene_id": scene_id,
                "version": version,
                "name": name,
                "description": description,
                "snapshot": frozen,
            }
            try:
                self.store.save_snapshot(
                    snapshot_id,
                    version=f"{scene_id}:{version}",
                    sha256=str(frozen.get("scene", {}).get("sha256") or frozen.get("checksum") or sha256_value(frozen)),
                    data=data,
                    complete=not bool(missing_snapshot_resources(frozen)),
                    missing=missing_snapshot_resources(frozen),
                )
            except ExperimentStoreError as exc:
                if exc.code == "SNAPSHOT_EXISTS":
                    raise ExperimentError("SCENE_VERSION_EXISTS", exc.message, "version") from exc
                raise
        if scene_id not in self._scenes:
            self._scenes[scene_id] = {
                "scene_id": scene_id,
                "name": name,
                "description": description,
                "created_at": time.time(),
                "versions": [],
            }
        scene = self._scenes[scene_id]
        if version in scene["versions"]:
            raise ExperimentError("SCENE_VERSION_EXISTS", f"Версия '{version}' уже существует и неизменяема", "version")
        entry = {
            "scene_id": scene_id,
            "version": version,
            "snapshot_id": f"{scene_id}:{version}",
            "name": name,
            "description": description,
            "created_at": time.time(),
            "sha256": str(frozen.get("scene", {}).get("sha256") or frozen.get("checksum") or ""),
            "complete": not bool(missing_snapshot_resources(frozen)),
            "missing": missing_snapshot_resources(frozen),
            "snapshot": frozen,
        }
        scene["versions"].append(version)
        self._versions[(scene_id, version)] = entry
        return self._version_summary(entry)

    def get_version(self, version_or_snapshot: Optional[str]) -> Optional[dict]:
        """Возвращает снимок версии по строке ``scene:version`` или версии."""
        if not version_or_snapshot:
            return None
        text = str(version_or_snapshot)
        for entry in self._versions.values():
            if text in (
                entry["version"],
                entry["snapshot_id"],
                f"{entry['scene_id']}:{entry['version']}",
                entry["snapshot_id"],
            ):
                return copy.deepcopy(entry["snapshot"])
        return None

    def current(self) -> Optional[dict]:
        """Последняя сохранённая версия, если библиотека не пуста."""
        if not self._versions:
            return None
        latest = max(
            self._versions.values(),
            key=lambda item: (item.get("created_at") or 0, item["scene_id"], item["version"]),
        )
        return copy.deepcopy(latest["snapshot"])

    def get_scene(self, scene_id: str, version: Optional[str] = None) -> dict:
        """Возвращает описание сцены или конкретной версии."""
        if scene_id not in self._scenes:
            raise ExperimentError("SCENE_NOT_FOUND", f"Сцена '{scene_id}' не найдена", "scene_id")
        scene = self._scenes[scene_id]
        versions = scene["versions"]
        if version is not None:
            key = (scene_id, version)
            if key not in self._versions:
                raise ExperimentError("SCENE_VERSION_NOT_FOUND", f"Версия '{version}' сцены '{scene_id}' не найдена", "version")
            result = self._version_summary(self._versions[key])
            result["snapshot"] = copy.deepcopy(self._versions[key]["snapshot"])
            return result
        result = self._version_summary(self._versions[(scene_id, versions[-1])])
        result["versions_list"] = [self._version_summary(self._versions[(scene_id, v)]) for v in versions]
        return result


def freeze_snapshot_for_experiment(
    snapshot: dict,
    *,
    name: str = "",
    description: str = "",
    store: Optional[ExperimentStore] = None,
) -> dict:
    """Фиксирует текущий снимок для опыта без обязательной записи в библиотеку."""
    frozen = copy.deepcopy(snapshot)
    frozen.setdefault("snapshot_id", f"snap_{uuid.uuid4().hex[:12]}")
    frozen.setdefault("version", f"exp-{int(time.time())}-{uuid.uuid4().hex[:6]}")
    missing = missing_snapshot_resources(frozen)
    if missing:
        frozen["complete"] = False
        frozen.setdefault("missing_resources", missing)
    if store is not None:
        store.save_snapshot(
            str(frozen["snapshot_id"]),
            version=str(frozen["version"]),
            sha256=str((frozen.get("scene") or {}).get("sha256") or frozen.get("checksum") or sha256_value(frozen)),
            data={"scene_id": "", "version": frozen["version"], "name": name, "description": description, "snapshot": frozen},
            complete=bool(frozen.get("complete", True)),
            missing=missing,
        )
    return frozen


def repeat(
    parent_id: str,
    overrides: Optional[dict] = None,
    *,
    store: Optional[ExperimentStore] = None,
    parent_experiment: Optional[dict] = None,
    profile: Any = None,
    registry: Any = None,
    now: Optional[float] = None,
) -> PreparedPlan:
    """Создаёт подготовленный повтор родителя с явными заменами.

    Использует сохранённые раскрытые старт, цель, версию сцены и параметры
    родителя, а не текущую живую сцену или изменившийся профиль. При
    отсутствии обязательного ресурса точный повтор блокируется с перечнем
    расхождений.
    """
    parent = parent_experiment
    if parent is None:
        if store is None:
            raise ExperimentError("PARENT_NOT_FOUND", "Не передано хранилище для чтения родительского эксперимента")
        parent = store.get_experiment(str(parent_id))
    if parent is None:
        raise ExperimentError("PARENT_NOT_FOUND", f"Родительский эксперимент '{parent_id}' не найден", "parent_id")
    config = parent.get("config") or {}
    saved_request = config.get("request") or config.get("prepared_request")
    if not saved_request:
        raise ExperimentError(
            "PARENT_INCOMPLETE",
            "В родительском эксперименте не сохранён исходный запрос для повтора",
            "parent_id",
        )
    saved_snapshots = copy.deepcopy(config.get("snapshots") or {})
    missing = []
    for key, snapshot in saved_snapshots.items():
        for item in missing_snapshot_resources(snapshot if isinstance(snapshot, dict) else {}):
            missing.append(f"{key}: {item}")
        if isinstance(snapshot, dict) and snapshot.get("complete") is False:
            for item in snapshot.get("missing_resources") or []:
                entry = f"{key}: {item}"
                if entry not in missing:
                    missing.append(entry)
            if not snapshot.get("missing_resources"):
                entry = f"{key}: снимок отмечен неполным"
                if entry not in missing:
                    missing.append(entry)
    if missing:
        raise ExperimentError(
            "REPEAT_BLOCKED",
            "Точный повтор недоступен из-за отсутствующих ресурсов: " + "; ".join(missing),
            "parent_id",
        )
    request_payload = copy.deepcopy(saved_request)
    override_payload = copy.deepcopy(overrides or {})
    if not isinstance(override_payload, dict):
        raise ExperimentError("INVALID_OVERRIDES", "Замены repeat должны быть объектом", "overrides")
    allowed = {
        "planners", "repeats", "parameters", "variants", "grid", "analysis",
        "name", "description", "tags", "metadata", "expected_scene_version",
        "cases", "tasks",
    }
    unknown = set(override_payload) - allowed
    if unknown:
        raise ExperimentError(
            "UNKNOWN_OVERRIDE",
            f"Неизвестные поля замены повтора: {', '.join(sorted(unknown))}",
            "overrides",
        )
    for key, value in override_payload.items():
        if key == "expected_scene_version" and isinstance(request_payload.get("tasks"), list) and request_payload["tasks"]:
            for case in request_payload["tasks"]:
                case["expected_scene_version"] = value
        else:
            request_payload[key] = copy.deepcopy(value)
    # При замене вариантов/сетки старая форма не должна оставаться конфликтом.
    if "variants" in override_payload and "grid" not in override_payload:
        request_payload.pop("grid", None)
    if "grid" in override_payload and "variants" not in override_payload:
        request_payload.pop("variants", None)
    request_payload["parent_id"] = str(parent_id)
    # Снимки родителя передаются без обращения к живой сцене.
    parsed_request = ExperimentRequest.from_dict(request_payload)
    if not isinstance(saved_snapshots, dict) or not saved_snapshots:
        raise ExperimentError(
            "PARENT_INCOMPLETE",
            "В родительском эксперименте отсутствуют сохранённые снимки сцены",
            "parent_id",
        )
    # Если задача ссылается на версию снимка, а сохранён только ключ current,
    # подставляем сохранённый снимок без чтения живой сцены.
    normalized_snapshots = dict(saved_snapshots)
    fallback = normalized_snapshots.get("current") or next(iter(normalized_snapshots.values()), None)
    if fallback is not None:
        if "current" not in normalized_snapshots:
            normalized_snapshots["current"] = copy.deepcopy(fallback)
        for case in parsed_request.cases:
            if case.expected_scene_version and case.expected_scene_version not in normalized_snapshots:
                normalized_snapshots[case.expected_scene_version] = copy.deepcopy(fallback)
    plan = prepare(
        parsed_request,
        profile or {},
        normalized_snapshots,
        registry or {},
        now=now,
        parent=config.get("prepared") or None,
    )
    plan.parent_id = str(parent_id)
    return plan


__all__ = [
    "PASSPORT_SCHEMA",
    "capture_snapshot",
    "decode_scene_cdr",
    "missing_snapshot_resources",
    "SnapshotLibrary",
    "freeze_snapshot_for_experiment",
    "repeat",
]
