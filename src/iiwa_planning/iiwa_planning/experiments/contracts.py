"""Версионированные контракты экспериментов планирования.

Модуль не зависит от ROS и контроллеров: он описывает запрос, раскрытые
варианты, подготовленный план и запись попытки, проверяет формы целей и
обеспечивает обратимое преобразование в строгий JSON.
"""

from __future__ import annotations

import copy
import hashlib
import json
import math
import time
from dataclasses import dataclass, field
from typing import Any, Iterable, Optional


SCHEMA_VERSION = "1"
SCHEMA_NAME = "iiwa-planner-experiment-v1"
JOINT_COUNT = 7
JOINT_NAMES = tuple(f"joint{i}" for i in range(1, JOINT_COUNT + 1))
MISSING = object()


class ExperimentError(ValueError):
    """Ошибка контракта эксперимента с кодом, полем и русской причиной."""

    def __init__(self, code: str, message: str, field: str = ""):
        self.code = str(code)
        self.message = str(message)
        self.field = str(field)
        super().__init__(self.message)

    def to_dict(self) -> dict:
        """Сериализуемый вид ошибки для REST и архива."""
        result = {"code": self.code, "message": self.message}
        if self.field:
            result["field"] = self.field
        return result


class StageStatus:
    """Допустимые статусы этапа попытки."""

    NOT_RUN = "not_run"
    OK = "ok"
    SUCCESS = "success"
    FAILED = "failed"
    ERROR = "error"
    TIMED_OUT = "timeout"
    CANCELLED = "cancelled"
    ABORTED = "aborted"
    PARTIAL = "partial"
    SKIPPED = "skipped"
    UNKNOWN = "unknown"
    MISSING = "missing"


class Outcome:
    """Исходы поиска, обработки и попытки в целом."""

    SUCCESS = "SUCCESS"
    FAILED = "FAILED"
    TIMEOUT = "TIMEOUT"
    CANCELLED = "CANCELLED"
    ABORTED = "ABORTED"
    INTERRUPTED = "INTERRUPTED"
    NOT_STARTED = "NOT_STARTED"


TERMINAL_OUTCOMES = frozenset(
    {
        Outcome.SUCCESS,
        Outcome.FAILED,
        Outcome.TIMEOUT,
        Outcome.CANCELLED,
        Outcome.ABORTED,
        Outcome.INTERRUPTED,
    }
)


def finite_float(value: Any, field_name: str) -> float:
    """Проверяет конечное число, отклоняя bool и строки."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ExperimentError(
            "INVALID_NUMBER",
            f"Поле '{field_name}' должно быть числом",
            field_name,
        )
    result = float(value)
    if not math.isfinite(result):
        raise ExperimentError(
            "INVALID_NUMBER",
            f"Поле '{field_name}' должно быть конечным числом",
            field_name,
        )
    return result


def joint_vector(value: Any, field_name: str) -> list[float]:
    """Проверяет семь конечных положений суставов в порядке joint1…joint7."""
    if not isinstance(value, (list, tuple)) or len(value) != JOINT_COUNT:
        raise ExperimentError(
            "INVALID_JOINTS",
            f"Поле '{field_name}' должно содержать ровно семь углов суставов",
            field_name,
        )
    return [finite_float(item, f"{field_name}[{index}]") for index, item in enumerate(value)]


def _normalize_pose(value: Any, field_name: str) -> dict:
    """Проверяет декартову позу в формах target или PoseInput."""
    if not isinstance(value, dict):
        raise ExperimentError(
            "INVALID_GOAL",
            f"Поле '{field_name}' должно быть объектом позы",
            field_name,
        )
    if isinstance(value.get("position"), dict) or isinstance(value.get("orientation"), dict):
        position = value.get("position") or {}
        orientation = value.get("orientation") or {}
        raw = {
            "x": position.get("x", 0.0),
            "y": position.get("y", 0.0),
            "z": position.get("z", 0.0),
            "a": orientation.get("a", 0.0),
            "b": orientation.get("b", 0.0),
            "c": orientation.get("c", 0.0),
        }
        if "qx" in orientation or "x" in orientation:
            # Кватернион не подменяется углами ABC; сохраняем как отдельную форму.
            raw = {
                "x": position.get("x", 0.0),
                "y": position.get("y", 0.0),
                "z": position.get("z", 0.0),
                "qx": orientation.get("x", 0.0),
                "qy": orientation.get("y", 0.0),
                "qz": orientation.get("z", 0.0),
                "qw": orientation.get("w", 1.0),
            }
    else:
        raw = dict(value)
    required = ("x", "y", "z")
    for key in required:
        if key not in raw:
            raise ExperimentError(
                "INVALID_GOAL",
                f"В позе '{field_name}' отсутствует координата '{key}'",
                f"{field_name}.{key}",
            )
    if "qx" in raw:
        result = {key: finite_float(raw.get(key, 0.0), f"{field_name}.{key}") for key in ("x", "y", "z", "qx", "qy", "qz", "qw")}
    else:
        result = {
            "x": finite_float(raw.get("x"), f"{field_name}.x"),
            "y": finite_float(raw.get("y"), f"{field_name}.y"),
            "z": finite_float(raw.get("z"), f"{field_name}.z"),
            "a": finite_float(raw.get("a", 0.0), f"{field_name}.a"),
            "b": finite_float(raw.get("b", 0.0), f"{field_name}.b"),
            "c": finite_float(raw.get("c", 0.0), f"{field_name}.c"),
        }
    allowed = set(result)
    extra = set(raw) - allowed
    if extra:
        raise ExperimentError(
            "UNKNOWN_GOAL_FIELD",
            f"Неизвестные поля позы '{field_name}': {', '.join(sorted(extra))}",
            field_name,
        )
    return result


def normalize_goal(payload: dict) -> dict:
    """Приводит цель к каноническому виду и отклоняет конфликтующие формы.

    Поддерживаются плоская форма ``goal_type`` + ``joints|target|name`` +
    ``frame_id`` и вложенная форма ``goal: {type, ...}``. Одновременное
    задание обеих форм или нескольких полезных нагрузок запрещено.
    """
    if not isinstance(payload, dict):
        raise ExperimentError("INVALID_GOAL", "Цель должна быть объектом", "goal")
    flat_keys = [key for key in ("goal_type", "joints", "target", "name", "frame_id") if key in payload]
    has_nested = "goal" in payload
    if has_nested and flat_keys:
        raise ExperimentError(
            "CONFLICTING_GOAL_FORMS",
            "Нельзя одновременно задавать поле goal и плоские поля цели",
            "goal",
        )
    if has_nested:
        nested = payload["goal"]
        if not isinstance(nested, dict):
            raise ExperimentError("INVALID_GOAL", "Поле 'goal' должно быть объектом", "goal")
        if "goal_type" in nested and "type" in nested:
            raise ExperimentError(
                "CONFLICTING_GOAL_FORMS",
                "В цели одновременно заданы type и goal_type",
                "goal",
            )
        source = dict(nested)
        goal_type = source.get("type", source.get("goal_type"))
    else:
        source = payload
        goal_type = source.get("goal_type")
    goal_type = str(goal_type or "").strip().lower()
    if goal_type not in ("joints", "pose", "named"):
        raise ExperimentError(
            "INVALID_GOAL_TYPE",
            "Тип цели должен быть одним из joints, pose или named",
            "goal.type",
        )
    has_joints = source.get("joints") is not None
    has_target = source.get("target") is not None or source.get("pose") is not None
    has_name = source.get("name") is not None or source.get("named_target") is not None
    payload_count = int(has_joints) + int(has_target) + int(has_name)
    if payload_count != 1:
        raise ExperimentError(
            "CONFLICTING_GOAL_FORMS",
            "Цель должна содержать ровно одну полезную нагрузку: joints, target или name",
            "goal",
        )
    result: dict[str, Any] = {"type": goal_type}
    if goal_type == "joints":
        if not has_joints:
            raise ExperimentError(
                "INVALID_GOAL",
                "Для цели joints требуется массив из семи суставов",
                "goal.joints",
            )
        result["joints"] = joint_vector(source.get("joints"), "goal.joints")
    elif goal_type == "pose":
        target = source.get("target", source.get("pose"))
        if target is None:
            raise ExperimentError(
                "INVALID_GOAL",
                "Для цели pose требуется поза target",
                "goal.target",
            )
        result["target"] = _normalize_pose(target, "goal.target")
        frame_id = str(source.get("frame_id") or "").strip()
        if not frame_id:
            raise ExperimentError(
                "FRAME_REQUIRED",
                "Для пространственной цели pose обязателен frame_id",
                "goal.frame_id",
            )
        result["frame_id"] = frame_id
    else:
        name = source.get("name", source.get("named_target"))
        if has_joints or has_target:
            raise ExperimentError(
                "CONFLICTING_GOAL_FORMS",
                "Именованная цель не может одновременно содержать суставы или позу",
                "goal",
            )
        if not isinstance(name, str) or not name.strip():
            raise ExperimentError(
                "INVALID_GOAL",
                "Для цели named требуется непустое имя name",
                "goal.name",
            )
        result["name"] = name.strip()
    allowed_source = {
        "type", "goal_type", "joints", "target", "pose", "name",
        "named_target", "frame_id", "avoid_collisions", "use_path_constraints",
        "path_constraints",
    }
    extra = set(source) - allowed_source
    if extra:
        raise ExperimentError(
            "UNKNOWN_GOAL_FIELD",
            f"Неизвестные поля цели: {', '.join(sorted(extra))}",
            "goal",
        )
    return result


def normalize_planner_pair(value: Any, field_name: str = "planners") -> tuple[str, str]:
    """Проверяет явную пару pipeline/planner_id."""
    if isinstance(value, dict):
        pipeline = str(value.get("pipeline") or "").strip()
        planner_id = str(value.get("planner_id") or value.get("planner") or "").strip()
    elif isinstance(value, str):
        text = str(value).strip()
        if text.count("/") != 1:
            raise ExperimentError(
                "INVALID_PLANNER_PAIR",
                f"Планировщик '{text}' должен быть задан парой pipeline/planner_id",
                field_name,
            )
        pipeline, planner_id = (part.strip() for part in text.split("/", 1))
    else:
        raise ExperimentError(
            "INVALID_PLANNER_PAIR",
            "Планировщик должен быть строкой pipeline/planner_id",
            field_name,
        )
    if not pipeline or not planner_id:
        raise ExperimentError(
            "INVALID_PLANNER_PAIR",
            "Пара pipeline/planner_id должна содержать оба имени",
            field_name,
        )
    if pipeline.lower() == "auto" or planner_id.lower() == "auto":
        raise ExperimentError(
            "AUTO_PLANNER_FORBIDDEN",
            "Автоматический выбор планировщика 'auto' запрещён",
            field_name,
        )
    return pipeline, planner_id


@dataclass
class Case:
    """Задача эксперимента: операция, старт и цель на зафиксированной сцене."""

    start: list[float]
    goal: dict
    operation_id: str = ""
    case_id: str = ""
    expected_scene_version: Optional[str] = None
    expected_revision: Optional[int] = None
    expected_epoch: Optional[int] = None
    group_name: str = "iiwa_arm"
    pose_link: str = "tool0"
    metadata: dict = field(default_factory=dict)
    schema_version: str = SCHEMA_VERSION

    @classmethod
    def from_dict(cls, payload: dict) -> "Case":
        """Разбирает задачу и проверяет старт, цель и версии сцены."""
        if not isinstance(payload, dict):
            raise ExperimentError("INVALID_CASE", "Описание задачи должно быть объектом", "case")
        version = str(payload.get("schema_version", payload.get("version", SCHEMA_VERSION)))
        if version not in (SCHEMA_VERSION, SCHEMA_NAME):
            raise ExperimentError(
                "UNSUPPORTED_SCHEMA",
                f"Неизвестная версия задачи: {version}",
                "case.schema_version",
            )
        if "start" not in payload and "start_joints" not in payload:
            raise ExperimentError("INVALID_CASE", "В задаче отсутствует стартовое состояние start", "case.start")
        start = joint_vector(payload.get("start", payload.get("start_joints")), "case.start")
        goal_flat_keys = ("goal_type", "joints", "target", "pose", "frame_id")
        if "goal" in payload:
            if any(key in payload for key in goal_flat_keys):
                raise ExperimentError(
                    "CONFLICTING_GOAL_FORMS",
                    "Нельзя одновременно задавать goal и плоские поля цели задачи",
                    "case.goal",
                )
            goal_input = {"goal": payload["goal"]}
        else:
            goal_input = {
                key: payload[key]
                for key in (
                    "goal_type", "joints", "target", "pose", "name",
                    "named_target", "frame_id", "avoid_collisions",
                    "use_path_constraints", "path_constraints",
                )
                if key in payload
            }
        goal = normalize_goal(goal_input)
        expected_revision = payload.get("expected_revision")
        if expected_revision is not None:
            try:
                expected_revision = int(expected_revision)
            except (TypeError, ValueError) as exc:
                raise ExperimentError("INVALID_CASE", "expected_revision должен быть целым числом", "case.expected_revision") from exc
            if expected_revision < 0:
                raise ExperimentError("INVALID_CASE", "expected_revision не может быть отрицательным", "case.expected_revision")
        expected_epoch = payload.get("expected_epoch")
        if expected_epoch is not None:
            try:
                expected_epoch = int(expected_epoch)
            except (TypeError, ValueError) as exc:
                raise ExperimentError("INVALID_CASE", "expected_epoch должен быть целым числом", "case.expected_epoch") from exc
            if expected_epoch < 0:
                raise ExperimentError("INVALID_CASE", "expected_epoch не может быть отрицательным", "case.expected_epoch")
        scene_version = payload.get("expected_scene_version", payload.get("scene_version"))
        if scene_version is not None:
            scene_version = str(scene_version).strip() or None
        group_name = str(payload.get("group_name", "iiwa_arm") or "iiwa_arm").strip()
        pose_link = str(payload.get("pose_link", "tool0") or "tool0").strip()
        metadata = payload.get("metadata") or {}
        if not isinstance(metadata, dict):
            raise ExperimentError("INVALID_CASE", "metadata должно быть объектом", "case.metadata")
        return cls(
            start=start,
            goal=goal,
            operation_id=str(payload.get("operation_id", "") or ""),
            case_id=str(payload.get("case_id", "") or ""),
            expected_scene_version=scene_version,
            expected_revision=expected_revision,
            expected_epoch=expected_epoch,
            group_name=group_name,
            pose_link=pose_link,
            metadata=copy.deepcopy(metadata),
            schema_version=SCHEMA_VERSION,
        )

    def to_dict(self) -> dict:
        """Обратимое JSON-представление задачи."""
        return {
            "schema_version": self.schema_version,
            "operation_id": self.operation_id,
            "case_id": self.case_id,
            "start": [float(v) for v in self.start],
            "goal": copy.deepcopy(self.goal),
            "expected_scene_version": self.expected_scene_version,
            "expected_revision": self.expected_revision,
            "expected_epoch": self.expected_epoch,
            "group_name": self.group_name,
            "pose_link": self.pose_link,
            "metadata": copy.deepcopy(self.metadata),
        }

    def canonical(self) -> dict:
        """Условия, влияющие на отпечаток и сравнение."""
        payload = self.to_dict()
        payload.pop("schema_version", None)
        payload.pop("metadata", None)
        return payload


@dataclass
class Variant:
    """Стабильный вариант раскрытых условий для пары алгоритмов."""

    variant_id: str
    pipeline: str
    planner_id: str
    factors: dict = field(default_factory=dict)
    parameters: dict = field(default_factory=dict)
    fingerprint: str = ""
    schema_version: str = SCHEMA_VERSION

    def to_dict(self) -> dict:
        return {
            "schema_version": self.schema_version,
            "variant_id": self.variant_id,
            "pipeline": self.pipeline,
            "planner_id": self.planner_id,
            "factors": copy.deepcopy(self.factors),
            "parameters": copy.deepcopy(self.parameters),
            "fingerprint": self.fingerprint,
        }

    @classmethod
    def from_dict(cls, payload: dict) -> "Variant":
        if not isinstance(payload, dict):
            raise ExperimentError("INVALID_VARIANT", "Вариант должен быть объектом", "variant")
        version = str(payload.get("schema_version", payload.get("version", SCHEMA_VERSION)))
        if version not in (SCHEMA_VERSION, SCHEMA_NAME):
            raise ExperimentError("UNSUPPORTED_SCHEMA", f"Неизвестная версия варианта: {version}", "variant.schema_version")
        pipeline, planner_id = normalize_planner_pair(
            {
                "pipeline": payload.get("pipeline", ""),
                "planner_id": payload.get("planner_id", ""),
            },
            "variant.pipeline",
        )
        factors = payload.get("factors") or {}
        parameters = payload.get("parameters") or {}
        if not isinstance(factors, dict) or not isinstance(parameters, dict):
            raise ExperimentError("INVALID_VARIANT", "factors и parameters должны быть объектами", "variant")
        variant_id = str(payload.get("variant_id") or "").strip()
        if not variant_id:
            variant_id = "var_" + sha256_value(self._identity_payload(pipeline, planner_id, factors, parameters))[:12]
        fingerprint = str(payload.get("fingerprint") or "") or sha256_value(
            {"pipeline": pipeline, "planner_id": planner_id, "factors": factors, "parameters": parameters}
        )
        return cls(
            variant_id=variant_id,
            pipeline=pipeline,
            planner_id=planner_id,
            factors=copy.deepcopy(factors),
            parameters=copy.deepcopy(parameters),
            fingerprint=fingerprint,
            schema_version=SCHEMA_VERSION,
        )

    @staticmethod
    def _identity_payload(pipeline: str, planner_id: str, factors: dict, parameters: dict) -> dict:
        return {
            "pipeline": pipeline,
            "planner_id": planner_id,
            "factors": factors,
            "parameters": parameters,
        }


@dataclass
class ExperimentRequest:
    """Версионированный запрос подготовки и запуска эксперимента."""

    cases: list[Case]
    planners: list[str]
    repeats: int = 1
    parameters: dict = field(default_factory=dict)
    variants: Optional[list[dict]] = None
    grid: Optional[dict] = None
    analysis: dict = field(default_factory=dict)
    parent_id: Optional[str] = None
    name: str = ""
    description: str = ""
    tags: list[str] = field(default_factory=list)
    metadata: dict = field(default_factory=dict)
    schema_version: str = SCHEMA_VERSION

    @classmethod
    def from_dict(cls, payload: dict) -> "ExperimentRequest":
        """Разбирает запрос, отклоняя смешение плоской и пакетной форм."""
        if not isinstance(payload, dict):
            raise ExperimentError("INVALID_REQUEST", "Запрос эксперимента должен быть объектом")
        version = str(payload.get("schema_version", payload.get("version", SCHEMA_VERSION)))
        if version not in (SCHEMA_VERSION, SCHEMA_NAME):
            raise ExperimentError(
                "UNSUPPORTED_SCHEMA",
                f"Неизвестная версия запроса эксперимента: {version}",
                "schema_version",
            )
        has_tasks = "tasks" in payload
        flat_case_keys = [key for key in ("start", "start_joints", "goal", "goal_type", "joints", "target", "frame_id") if key in payload]
        if has_tasks and flat_case_keys:
            raise ExperimentError(
                "CONFLICTING_CASE_FORM",
                "Нельзя одновременно задавать tasks и плоские поля единственной задачи",
                "tasks",
            )
        if has_tasks:
            raw_cases = payload.get("tasks")
            if not isinstance(raw_cases, list) or not raw_cases:
                raise ExperimentError("INVALID_REQUEST", "Список tasks должен быть непустым массивом", "tasks")
            cases = [Case.from_dict(item) for item in raw_cases]
        else:
            case_payload = {
                key: payload[key]
                for key in (
                    "operation_id", "case_id", "start", "start_joints", "goal",
                    "goal_type", "joints", "target", "name", "frame_id",
                    "expected_scene_version", "scene_version", "expected_revision",
                    "expected_epoch", "group_name", "pose_link", "metadata",
                )
                if key in payload
            }
            goal_flat_keys = (
                "goal_type", "joints", "target", "pose", "name",
                "named_target", "frame_id", "avoid_collisions",
                "use_path_constraints", "path_constraints",
            )
            if "goal" in case_payload:
                if any(key in case_payload for key in goal_flat_keys):
                    raise ExperimentError(
                        "CONFLICTING_GOAL_FORMS",
                        "Нельзя одновременно задавать goal и плоские поля цели",
                        "goal",
                    )
                case_payload["goal"] = normalize_goal({"goal": case_payload["goal"]})
            else:
                goal_input = {
                    key: case_payload[key]
                    for key in goal_flat_keys
                    if key in case_payload
                }
                case_payload["goal"] = normalize_goal(goal_input)
            for key in goal_flat_keys:
                case_payload.pop(key, None)
            # Метаданные запроса не должны попадать в метаданные задачи.
            case_payload.pop("metadata", None)
            if "metadata" in payload and isinstance(payload["metadata"], dict):
                case_payload["metadata"] = copy.deepcopy(payload["metadata"])
            cases = [Case.from_dict(case_payload)]
        raw_planners = payload.get("planners")
        if not isinstance(raw_planners, list) or not raw_planners:
            raise ExperimentError(
                "PLANNER_SELECTION_REQUIRED",
                "Не задан явный список планировщиков pipeline/planner_id",
                "planners",
            )
        planners: list[str] = []
        seen: set[tuple[str, str]] = set()
        for index, item in enumerate(raw_planners):
            pair = normalize_planner_pair(item, f"planners[{index}]")
            if pair in seen:
                raise ExperimentError(
                    "DUPLICATE_PLANNER",
                    f"Планировщик '{pair[0]}/{pair[1]}' указан повторно",
                    f"planners[{index}]",
                )
            seen.add(pair)
            planners.append(f"{pair[0]}/{pair[1]}")
        repeats = payload.get("repeats", 1)
        if isinstance(repeats, bool):
            raise ExperimentError("INVALID_REPEATS", "Число повторов должно быть целым числом", "repeats")
        try:
            repeats = int(repeats)
        except (TypeError, ValueError) as exc:
            raise ExperimentError("INVALID_REPEATS", "Число повторов должно быть целым числом", "repeats") from exc
        if repeats <= 0:
            raise ExperimentError("INVALID_REPEATS", "Число повторов должно быть положительным", "repeats")
        parameters = payload.get("parameters") or {}
        if not isinstance(parameters, dict):
            raise ExperimentError("INVALID_PARAMETERS", "parameters должно быть объектом", "parameters")
        variants = payload.get("variants")
        if variants is not None and not isinstance(variants, list):
            raise ExperimentError("INVALID_VARIANTS", "variants должно быть массивом", "variants")
        grid = payload.get("grid")
        if grid is not None and not isinstance(grid, dict):
            raise ExperimentError("INVALID_GRID", "grid должно быть объектом", "grid")
        if variants is not None and grid is not None:
            raise ExperimentError(
                "CONFLICTING_VARIANT_FORMS",
                "Нельзя одновременно задавать variants и grid",
                "variants",
            )
        analysis = payload.get("analysis") or {}
        if not isinstance(analysis, dict):
            raise ExperimentError("INVALID_ANALYSIS", "analysis должно быть объектом", "analysis")
        tags = payload.get("tags") or []
        if not isinstance(tags, list) or any(not isinstance(item, str) for item in tags):
            raise ExperimentError("INVALID_REQUEST", "tags должно быть массивом строк", "tags")
        metadata = payload.get("metadata") or {}
        if not isinstance(metadata, dict):
            raise ExperimentError("INVALID_REQUEST", "metadata должно быть объектом", "metadata")
        return cls(
            cases=cases,
            planners=planners,
            repeats=repeats,
            parameters=copy.deepcopy(parameters),
            variants=copy.deepcopy(variants),
            grid=copy.deepcopy(grid),
            analysis=copy.deepcopy(analysis),
            parent_id=str(payload.get("parent_id") or "") or None,
            name=str(payload.get("name") or ""),
            description=str(payload.get("description") or ""),
            tags=list(tags),
            metadata=copy.deepcopy(metadata),
            schema_version=SCHEMA_VERSION,
        )

    def to_dict(self) -> dict:
        """Обратимое JSON-представление запроса."""
        payload = {
            "schema_version": self.schema_version,
            "tasks": [case.to_dict() for case in self.cases],
            "planners": list(self.planners),
            "repeats": self.repeats,
            "parameters": copy.deepcopy(self.parameters),
            "analysis": copy.deepcopy(self.analysis),
            "name": self.name,
            "description": self.description,
            "tags": list(self.tags),
            "metadata": copy.deepcopy(self.metadata),
        }
        if self.variants is not None:
            payload["variants"] = copy.deepcopy(self.variants)
        if self.grid is not None:
            payload["grid"] = copy.deepcopy(self.grid)
        if self.parent_id:
            payload["parent_id"] = self.parent_id
        return payload

    def canonical(self) -> dict:
        """Канонические условия без идентификаторов и метаданных запроса."""
        payload = self.to_dict()
        payload.pop("schema_version", None)
        payload.pop("parent_id", None)
        payload.pop("name", None)
        payload.pop("description", None)
        payload.pop("tags", None)
        payload.pop("metadata", None)
        payload["tasks"] = [case.canonical() for case in self.cases]
        return payload


@dataclass
class PreparedPlan:
    """Проверенный до материализации план эксперимента."""

    preparation_id: str
    fingerprint: str
    created_at: float
    expires_at: float
    cases: list[Case]
    variants: list[Variant]
    series_plan: list[dict]
    attempts: int
    slots: list[dict] = field(default_factory=list)
    differences: list[dict] = field(default_factory=list)
    estimated_bytes: int = 0
    quota: dict = field(default_factory=dict)
    request: dict = field(default_factory=dict)
    snapshots: dict = field(default_factory=dict)
    parent_id: Optional[str] = None
    schema_version: str = SCHEMA_VERSION

    @property
    def total_attempts(self) -> int:
        """Совместимый псевдоним числа попыток."""
        return int(self.attempts)

    def to_dict(self) -> dict:
        return {
            "schema_version": self.schema_version,
            "preparation_id": self.preparation_id,
            "fingerprint": self.fingerprint,
            "created_at": float(self.created_at),
            "expires_at": float(self.expires_at),
            "cases": [case.to_dict() for case in self.cases],
            "variants": [variant.to_dict() for variant in self.variants],
            "series_plan": copy.deepcopy(self.series_plan),
            "slots": copy.deepcopy(self.slots),
            "attempts": int(self.attempts),
            "differences": copy.deepcopy(self.differences),
            "estimated_bytes": int(self.estimated_bytes),
            "quota": copy.deepcopy(self.quota),
            "request": copy.deepcopy(self.request),
            "snapshots": copy.deepcopy(self.snapshots),
            "parent_id": self.parent_id,
        }

    @classmethod
    def from_dict(cls, payload: dict) -> "PreparedPlan":
        if not isinstance(payload, dict):
            raise ExperimentError("INVALID_PLAN", "Подготовленный план должен быть объектом", "plan")
        return cls(
            preparation_id=str(payload.get("preparation_id", "")),
            fingerprint=str(payload.get("fingerprint", "")),
            created_at=float(payload.get("created_at", 0.0)),
            expires_at=float(payload.get("expires_at", 0.0)),
            cases=[Case.from_dict(item) for item in payload.get("cases", [])],
            variants=[Variant.from_dict(item) for item in payload.get("variants", [])],
            series_plan=copy.deepcopy(payload.get("series_plan", [])),
            attempts=int(payload.get("attempts", 0)),
            slots=copy.deepcopy(payload.get("slots", [])),
            differences=copy.deepcopy(payload.get("differences", [])),
            estimated_bytes=int(payload.get("estimated_bytes", 0)),
            quota=copy.deepcopy(payload.get("quota", {})),
            request=copy.deepcopy(payload.get("request", {})),
            snapshots=copy.deepcopy(payload.get("snapshots", {})),
            parent_id=str(payload.get("parent_id") or "") or None,
            schema_version=str(payload.get("schema_version", SCHEMA_VERSION)),
        )


@dataclass
class RunRecord:
    """Версионированная запись одной фактически начатой попытки."""

    run_id: str
    experiment_id: str
    series_id: str
    slot_id: str
    case_id: str
    variant_id: str
    pipeline: str
    planner_id: str
    operation_id: str = ""
    repeat: int = 1
    order: int = 0
    seed: Optional[int] = None
    seed_requested: Optional[int] = None
    seed_confirmed: Optional[int] = None
    seed_absence_reason: str = ""
    outcome: str = Outcome.NOT_STARTED
    stage: str = StageStatus.NOT_RUN
    code: str = ""
    message: str = ""
    planning_time_s: Optional[float] = None
    duration_s: Optional[float] = None
    retry_of: Optional[str] = None
    warmup: bool = False
    partial: bool = False
    started_at: Optional[float] = None
    finished_at: Optional[float] = None
    stages: dict = field(default_factory=dict)
    timings: dict = field(default_factory=dict)
    parameters: dict = field(default_factory=dict)
    metrics: dict = field(default_factory=dict)
    diagnostics: dict = field(default_factory=dict)
    artifacts: list[dict] = field(default_factory=list)
    schema_version: str = SCHEMA_VERSION

    def to_dict(self) -> dict:
        return {
            "schema_version": self.schema_version,
            "run_id": self.run_id,
            "experiment_id": self.experiment_id,
            "series_id": self.series_id,
            "slot_id": self.slot_id,
            "case_id": self.case_id,
            "variant_id": self.variant_id,
            "operation_id": self.operation_id,
            "pipeline": self.pipeline,
            "planner_id": self.planner_id,
            "repeat": int(self.repeat),
            "order": int(self.order),
            "seed": self.seed,
            "seed_requested": self.seed_requested,
            "seed_confirmed": self.seed_confirmed,
            "seed_absence_reason": self.seed_absence_reason,
            "outcome": self.outcome,
            "stage": self.stage,
            "code": self.code,
            "message": self.message,
            "planning_time_s": self.planning_time_s,
            "duration_s": self.duration_s,
            "retry_of": self.retry_of,
            "warmup": bool(self.warmup),
            "partial": bool(self.partial),
            "started_at": self.started_at,
            "finished_at": self.finished_at,
            "stages": copy.deepcopy(self.stages),
            "timings": copy.deepcopy(self.timings),
            "parameters": copy.deepcopy(self.parameters),
            "metrics": copy.deepcopy(self.metrics),
            "diagnostics": copy.deepcopy(self.diagnostics),
            "artifacts": copy.deepcopy(self.artifacts),
        }

    @classmethod
    def from_dict(cls, payload: dict) -> "RunRecord":
        if not isinstance(payload, dict):
            raise ExperimentError("INVALID_RUN", "Запись попытки должна быть объектом", "run")
        return cls(
            run_id=str(payload.get("run_id", "")),
            experiment_id=str(payload.get("experiment_id", "")),
            series_id=str(payload.get("series_id", "")),
            slot_id=str(payload.get("slot_id", "")),
            case_id=str(payload.get("case_id", "")),
            variant_id=str(payload.get("variant_id", "")),
            pipeline=str(payload.get("pipeline", "")),
            planner_id=str(payload.get("planner_id", "")),
            operation_id=str(payload.get("operation_id", "")),
            repeat=int(payload.get("repeat", 1)),
            order=int(payload.get("order", 0)),
            seed=payload.get("seed"),
            seed_requested=payload.get("seed_requested"),
            seed_confirmed=payload.get("seed_confirmed"),
            seed_absence_reason=str(payload.get("seed_absence_reason", "")),
            outcome=str(payload.get("outcome", Outcome.NOT_STARTED)),
            stage=str(payload.get("stage", StageStatus.NOT_RUN)),
            code=str(payload.get("code", "")),
            message=str(payload.get("message", "")),
            planning_time_s=payload.get("planning_time_s"),
            duration_s=payload.get("duration_s"),
            retry_of=payload.get("retry_of"),
            warmup=bool(payload.get("warmup", False)),
            partial=bool(payload.get("partial", False)),
            started_at=payload.get("started_at"),
            finished_at=payload.get("finished_at"),
            stages=copy.deepcopy(payload.get("stages") or {}),
            timings=copy.deepcopy(payload.get("timings") or {}),
            parameters=copy.deepcopy(payload.get("parameters") or {}),
            metrics=copy.deepcopy(payload.get("metrics") or {}),
            diagnostics=copy.deepcopy(payload.get("diagnostics") or {}),
            artifacts=copy.deepcopy(payload.get("artifacts") or []),
            schema_version=str(payload.get("schema_version", SCHEMA_VERSION)),
        )


def canonical_json(value: Any) -> str:
    """Возвращает канонический JSON: сортировка ключей, без NaN и Inf."""
    cleaned = _clean(value)
    return json.dumps(
        cleaned,
        ensure_ascii=False,
        sort_keys=True,
        separators=(",", ":"),
        allow_nan=False,
    )


def _clean(value: Any) -> Any:
    """Нормализует контейнеры и отвергает нечисловые float в каноническом JSON."""
    if isinstance(value, dict):
        return {str(key): _clean(item) for key, item in value.items() if item is not MISSING}
    if isinstance(value, (list, tuple)):
        return [_clean(item) for item in value if item is not MISSING]
    if isinstance(value, bool) or value is None or isinstance(value, str):
        return value
    if isinstance(value, (int,)):
        return int(value)
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ExperimentError("INVALID_NUMBER", "Канонический JSON не допускает NaN и Inf")
        return float(value)
    return str(value)


def sha256_value(value: Any) -> str:
    """SHA-256 канонического JSON значения."""
    return hashlib.sha256(canonical_json(value).encode("utf-8")).hexdigest()


def make_id(prefix: str) -> str:
    """Генерирует внутренний идентификатор с безопасным префиксом."""
    import uuid

    return f"{str(prefix)}_{uuid.uuid4().hex[:16]}"


def now_seconds() -> float:
    """Текущее монотонное представление UTC в секундах."""
    return float(time.time())


def make_stage(stage: str, status: str, *, started_at: Optional[float] = None, finished_at: Optional[float] = None, code: str = "", message: str = "", details: Optional[dict] = None) -> dict:
    """Строит запись этапа с монотонными границами и русской причиной."""
    return {
        "stage": str(stage),
        "status": str(status),
        "started_at": started_at,
        "finished_at": finished_at,
        "duration_s": (
            float(finished_at - started_at)
            if started_at is not None and finished_at is not None
            else None
        ),
        "code": str(code),
        "message": str(message),
        "details": copy.deepcopy(details or {}),
    }


def validate_stage_sequence(stages: Iterable[dict]) -> bool:
    """Проверяет, что границы этапов не убывают внутри известных значений."""
    previous_end: Optional[float] = None
    for stage in stages:
        start = stage.get("started_at")
        end = stage.get("finished_at")
        if start is not None and end is not None and float(end) < float(start):
            return False
        if previous_end is not None and start is not None and float(start) < previous_end - 1e-9:
            return False
        if end is not None:
            previous_end = float(end)
    return True


__all__ = [
    "SCHEMA_VERSION",
    "SCHEMA_NAME",
    "JOINT_COUNT",
    "JOINT_NAMES",
    "MISSING",
    "ExperimentError",
    "StageStatus",
    "Outcome",
    "TERMINAL_OUTCOMES",
    "Case",
    "Variant",
    "ExperimentRequest",
    "PreparedPlan",
    "RunRecord",
    "normalize_goal",
    "normalize_planner_pair",
    "finite_float",
    "joint_vector",
    "canonical_json",
    "sha256_value",
    "make_id",
    "now_seconds",
    "make_stage",
    "validate_stage_sequence",
]
