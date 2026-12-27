"""Pydantic-схемы REST API /api/v1 с русскими описаниями и примерами.

Все линейные величины заданы в единицах SI (метры, радианы, секунды),
ориентация — углами KUKA ABC (ZYX: A — рыскание, B — тангаж, C — крен)
в радианах. Пространственные цели требуют явного frame_id.
"""

from __future__ import annotations

import math
from typing import Literal, Optional

from pydantic import BaseModel, ConfigDict, Field, field_validator, model_validator


class ApiModel(BaseModel):
    """Базовый класс схем с запретом лишних полей и русскими ошибками."""

    model_config = ConfigDict(extra="forbid")


def _finite(value: float, field_name: str) -> float:
    """Проверяет конечность числа и возвращает float."""
    if not math.isfinite(float(value)):
        raise ValueError(f"Поле '{field_name}' должно быть конечным числом")
    return float(value)


class PoseInput(ApiModel):
    """Декартова поза TCP: метры и углы KUKA ABC (ZYX) в радианах."""

    x: float = Field(..., description="Координата X в метрах")
    y: float = Field(..., description="Координата Y в метрах")
    z: float = Field(..., description="Координата Z в метрах")
    a: float = Field(0.0, description="Угол A (рыскание ZYX, KUKA ABC) в радианах")
    b: float = Field(0.0, description="Угол B (тангаж ZYX, KUKA ABC) в радианах")
    c: float = Field(0.0, description="Угол C (крен ZYX, KUKA ABC) в радианах")

    model_config = ConfigDict(
        extra="forbid",
        json_schema_extra={
            "example": {
                "x": 0.4,
                "y": 0.2,
                "z": 0.5,
                "a": 0.0,
                "b": 1.57,
                "c": 0.0,
            }
        },
    )

    @field_validator("x", "y", "z", "a", "b", "c")
    @classmethod
    def _check_finite(cls, value: float, info) -> float:
        return _finite(value, info.field_name)


class Vector3Input(ApiModel):
    """Трёхмерный вектор в единицах SI."""

    x: float = Field(0.0, description="Компонента X")
    y: float = Field(0.0, description="Компонента Y")
    z: float = Field(0.0, description="Компонента Z")

    @field_validator("x", "y", "z")
    @classmethod
    def _check_finite(cls, value: float, info) -> float:
        return _finite(value, info.field_name)


class DimensionsInput(ApiModel):
    """Размеры объекта сцены в метрах (box: x,y,z; cylinder: диаметр, диаметр, высота)."""

    x: float = Field(..., gt=0.0, description="Размер X в метрах")
    y: float = Field(..., gt=0.0, description="Размер Y в метрах")
    z: float = Field(..., gt=0.0, description="Размер Z в метрах")


class ErrorInfo(ApiModel):
    """Машинный код и русское сообщение ошибки."""

    code: str = Field(..., description="Стабильный машинный код ошибки")
    message: str = Field(..., description="Русское описание причины ошибки")


class ErrorResponse(ApiModel):
    """Единый формат ошибки REST API."""

    success: bool = Field(False, description="Признак неуспешной операции")
    error: ErrorInfo = Field(..., description="Описание ошибки")
    task_id: Optional[str] = Field(
        None, description="Идентификатор задачи, если ошибка относится к задаче"
    )

    model_config = ConfigDict(
        extra="forbid",
        json_schema_extra={
            "example": {
                "success": False,
                "error": {
                    "code": "MOTION_LOCKED",
                    "message": "Движение заблокировано Motion Manager: выполните unlock",
                },
            }
        },
    )


class OkResponse(BaseModel):
    """Универсальный успешный ответ с дополнительными полями."""

    model_config = ConfigDict(extra="allow")
    success: bool = Field(True, description="Признак успешного выполнения")
    message: str = Field("", description="Русское сообщение о результате")


class TaskAccepted(ApiModel):
    """Ответ HTTP 202: задача принята ROS-владельцем Motion Manager.

    Опрашивайте GET /api/v1/tasks/{task_id} до терминального состояния
    succeeded/failed/canceled, затем читайте результат из
    GET /api/v1/tasks/{task_id}/result.
    """

    task_id: str = Field(
        ...,
        description=(
            "Идентификатор задачи Motion Manager для опроса "
            "GET /api/v1/tasks/{task_id} и /result"
        ),
    )
    state: str = Field(
        "queued",
        description="Начальное состояние задачи: queued (задача в очереди Motion Manager)",
    )

    model_config = ConfigDict(
        extra="forbid",
        json_schema_extra={
            "example": {
                "task_id": "task-0123456789ab",
                "state": "queued",
            }
        },
    )


class MotionCommon(ApiModel):
    """Общие поля запроса движения: планировщик, масштабы, режим и таймаут.

    Все линейные величины заданы в SI: метры, радианы, секунды. Поля pipeline
    и planner обязательны и проверяются по реестру MoveIt; автовыбор запрещён.
    Успешный POST возвращает HTTP 202 с task_id, состояние которого читается
    через /api/v1/tasks/{task_id} и /result.
    """

    pipeline: str = Field(
        ...,
        min_length=1,
        description=(
            "Обязательный явный конвейер планирования MoveIt: "
            "pilz_industrial_motion_planner (псевдоним pilz), ompl, chomp или stomp. "
            "Допустимые значения см. GET /api/v1/planners/pipelines."
        ),
    )
    planner: str = Field(
        ...,
        min_length=1,
        description=(
            "Обязательный явный планировщик внутри конвейера: для "
            "pilz_industrial_motion_planner — PTP, LIN, CIRC или SEQUENCE; "
            "для ompl — например RRTConnect; для chomp — CHOMP; для stomp — STOMP. "
            "Полный реестр: GET /api/v1/planners."
        ),
    )
    velocity_scale: float = Field(
        0.2,
        gt=0.0,
        le=1.0,
        description=(
            "Масштаб скорости в диапазоне (0, 1] от лимитов joint_limits.yaml "
            "(0.2 — 20% максимальной скорости)"
        ),
    )
    acceleration_scale: float = Field(
        0.1,
        gt=0.0,
        le=1.0,
        description=(
            "Масштаб ускорения в диапазоне (0, 1] от лимитов joint_limits.yaml "
            "(0.1 — 10% максимального ускорения)"
        ),
    )
    mode: Literal["plan_only", "plan_and_execute"] = Field(
        "plan_only",
        description=(
            "Режим выполнения: plan_only — только спланировать и сохранить план без "
            "движения (в результате будут plan_id и trajectory_id); plan_and_execute — "
            "спланировать и исполнить через Motion Manager. Оба режима возвращают 202 "
            "и task_id для опроса /api/v1/tasks/{task_id} и /result."
        ),
    )
    planning_time: float = Field(
        0.0,
        ge=0.0,
        le=60.0,
        description=(
            "Бюджет планирования в секундах (0 — значение профиля planning_profile.yaml; "
            "например 2.0)"
        ),
    )

    @field_validator("pipeline", "planner")
    @classmethod
    def _reject_auto(cls, value: str) -> str:
        text = str(value).strip()
        if not text:
            raise ValueError("Выбор планировщика обязателен")
        if text.lower() == "auto":
            raise ValueError("Автоматический выбор планировщика 'auto' запрещён")
        return text

    @field_validator("velocity_scale", "acceleration_scale", "planning_time")
    @classmethod
    def _check_finite_common(cls, value: float, info) -> float:
        return _finite(value, info.field_name)


class MotionJointsRequest(MotionCommon):
    """Суставная цель: семь положений joint1…joint7 в радианах (рад).

    Порядок значений фиксирован: joint1, joint2, joint3, joint4, joint5,
    joint6, joint7. Положения проверяются по joint_limits.yaml. Поля pipeline
    и planner обязательны; для суставной цели подходят pilz_industrial_motion_planner/PTP,
    ompl/RRTConnect, chomp/CHOMP, stomp/STOMP.
    """

    joints: list[float] = Field(
        ...,
        min_length=7,
        max_length=7,
        description=(
            "Семь целевых положений joint1…joint7 в радианах (рад) в фиксированном "
            "порядке joint1…joint7"
        ),
    )

    @field_validator("joints")
    @classmethod
    def _check_joints(cls, values: list[float]) -> list[float]:
        return [_finite(value, "joints") for value in values]

    model_config = ConfigDict(
        extra="forbid",
        json_schema_extra={
            "example": {
                "joints": [0.0, 0.0, 0.0, -1.57, 0.0, 1.57, 0.0],
                "pipeline": "pilz_industrial_motion_planner",
                "planner": "PTP",
                "velocity_scale": 0.2,
                "acceleration_scale": 0.1,
                "mode": "plan_and_execute",
            }
        },
    )


class MotionPoseRequest(MotionCommon):
    """Декартова цель TCP: метры и углы KUKA ABC (ZYX) в радианах.

    target задаёт x/y/z в метрах и a/b/c (A — рыскание, B — тангаж, C — крен,
    порядок ZYX KUKA ABC) в радианах. Поле frame_id обязательно (обычно
    base_link или world). Для точечного движения подходит
    pilz_industrial_motion_planner/LIN, для обхода препятствий — ompl/RRTConnect.
    """

    target: PoseInput = Field(
        ...,
        description=(
            "Целевая поза TCP: x/y/z в метрах, a/b/c — углы KUKA ABC (ZYX) в радианах"
        ),
    )
    frame_id: str = Field(
        ...,
        min_length=1,
        description=(
            "Обязательная система отсчёта пространственной цели: base_link или world"
        ),
    )

    model_config = ConfigDict(
        extra="forbid",
        json_schema_extra={
            "example": {
                "target": {
                    "x": 0.4,
                    "y": 0.2,
                    "z": 0.5,
                    "a": 0.0,
                    "b": 1.57,
                    "c": 0.0,
                },
                "frame_id": "base_link",
                "pipeline": "pilz_industrial_motion_planner",
                "planner": "LIN",
                "velocity_scale": 0.2,
                "acceleration_scale": 0.1,
                "mode": "plan_and_execute",
            }
        },
    )


class MotionRelativeRequest(MotionCommon):
    """Относительное смещение TCP в заданном фрейме.

    relative — смещение в метрах и углах KUKA ABC (ZYX) в радианах; frame_id
    обязателен (base_link, world или tcp). Итоговая цель проверяется Motion
    Manager по лимитам, сцене и коллизиям.
    """

    relative: PoseInput = Field(
        ...,
        description=(
            "Относительное смещение TCP: метры и углы KUKA ABC (ZYX) в радианах"
        ),
    )
    frame_id: str = Field(
        ...,
        min_length=1,
        description="Обязательная система отсчёта смещения: base_link, world или tcp",
    )

    model_config = ConfigDict(
        extra="forbid",
        json_schema_extra={
            "example": {
                "relative": {
                    "x": 0.02,
                    "y": 0.0,
                    "z": 0.0,
                    "a": 0.0,
                    "b": 0.0,
                    "c": 0.0,
                },
                "frame_id": "base_link",
                "pipeline": "pilz_industrial_motion_planner",
                "planner": "LIN",
                "velocity_scale": 0.2,
                "acceleration_scale": 0.1,
                "mode": "plan_only",
            }
        },
    )


class MotionNamedRequest(MotionCommon):
    """Именованная позиция joint1…joint7 (в радианах) из SRDF или хранилища Motion Manager."""

    name: str = Field(
        ...,
        min_length=1,
        description=(
            "Имя именованной позиции, например home, work или transport "
            "(положения joint1…joint7 хранятся в радианах; см. GET /api/v1/positions)"
        ),
    )

    model_config = ConfigDict(
        extra="forbid",
        json_schema_extra={
            "example": {
                "name": "work",
                "pipeline": "pilz_industrial_motion_planner",
                "planner": "PTP",
                "velocity_scale": 0.2,
                "acceleration_scale": 0.1,
                "mode": "plan_only",
            }
        },
    )


class MotionCartesianRequest(MotionCommon):
    """Cartesian Path: последовательность декартовых точек TCP в метрах.

    Каждая точка содержит x/y/z в метрах и a/b/c KUKA ABC (ZYX) в радианах;
    frame_id обязателен. Для обхода ограничений и коллизий выбирайте
    ompl/RRTConnect, chomp/CHOMP или stomp/STOMP.
    """

    poses: list[PoseInput] = Field(
        ...,
        min_length=1,
        description=(
            "Точки декартова пути TCP: x/y/z в метрах и a/b/c KUKA ABC (ZYX) в радианах"
        ),
    )
    frame_id: str = Field(
        ...,
        min_length=1,
        description="Обязательная система отсчёта точек пути: base_link или world",
    )

    model_config = ConfigDict(
        extra="forbid",
        json_schema_extra={
            "example": {
                "poses": [
                    {
                        "x": 0.4,
                        "y": 0.0,
                        "z": 0.5,
                        "a": 0.0,
                        "b": 1.57,
                        "c": 0.0,
                    },
                    {
                        "x": 0.42,
                        "y": 0.0,
                        "z": 0.5,
                        "a": 0.0,
                        "b": 1.57,
                        "c": 0.0,
                    },
                ],
                "frame_id": "base_link",
                "pipeline": "ompl",
                "planner": "RRTConnect",
                "velocity_scale": 0.2,
                "acceleration_scale": 0.1,
                "mode": "plan_only",
            }
        },
    )


class SegmentRequest(ApiModel):
    """Сегмент промышленной последовательности Pilz."""

    motion: Literal["ptp", "lin", "circ"] = Field(
        ..., description="Тип движения сегмента: ptp, lin или circ"
    )
    goal_type: Literal["joints", "pose"] = Field(
        ..., description="Тип цели сегмента: joints или pose"
    )
    joints: Optional[list[float]] = Field(
        None, min_length=7, max_length=7, description="Цель суставов в радианах"
    )
    pose: Optional[PoseInput] = Field(None, description="Декартова цель сегмента")
    center: Optional[PoseInput] = Field(None, description="Центр дуги CIRC")
    intermediate: Optional[PoseInput] = Field(
        None, description="Промежуточная точка дуги CIRC"
    )
    blend_radius: float = Field(0.0, ge=0.0, description="Радиус сглаживания перехода [м]")
    velocity_scale: float = Field(
        0.0, ge=0.0, le=1.0, description="Масштаб скорости сегмента (0 — общий)"
    )
    acceleration_scale: float = Field(
        0.0, ge=0.0, le=1.0, description="Масштаб ускорения сегмента (0 — общий)"
    )

    @model_validator(mode="after")
    def _check_goal(self):
        if self.goal_type == "joints":
            if self.joints is None or len(self.joints) != 7:
                raise ValueError("Для цели joints требуется семь положений суставов")
            _ = [_finite(v, "joints") for v in self.joints]
        else:
            if self.pose is None:
                raise ValueError("Для цели pose требуется поле pose")
        return self


class MotionCircularRequest(MotionCommon):
    """Дуговое движение CIRC по центру или промежуточной точке.

    Требует pilz_industrial_motion_planner/CIRC, обязательный frame_id и ровно
    одну геометрию дуги: center (центр окружности) или intermediate
    (промежуточная точка). Координаты в метрах, ориентация — KUKA ABC (ZYX) в радианах.
    """

    target: PoseInput = Field(
        ..., description="Конечная поза дуги: метры и углы KUKA ABC (ZYX) в радианах"
    )
    center: Optional[PoseInput] = Field(
        None, description="Центр окружности дуги: метры и углы KUKA ABC (ZYX)"
    )
    intermediate: Optional[PoseInput] = Field(
        None, description="Промежуточная точка дуги: метры и углы KUKA ABC (ZYX)"
    )
    frame_id: str = Field(
        ...,
        min_length=1,
        description="Обязательная система отсчёта цели дуги: base_link или world",
    )

    @model_validator(mode="after")
    def _check_geometry(self):
        if self.center is None and self.intermediate is None:
            raise ValueError(
                "Для круговой цели требуется центр окружности center или промежуточная точка intermediate"
            )
        return self

    model_config = ConfigDict(
        extra="forbid",
        json_schema_extra={
            "example": {
                "target": {
                    "x": 0.45,
                    "y": 0.1,
                    "z": 0.5,
                    "a": 0.0,
                    "b": 1.57,
                    "c": 0.0,
                },
                "intermediate": {
                    "x": 0.43,
                    "y": 0.05,
                    "z": 0.5,
                    "a": 0.0,
                    "b": 1.57,
                    "c": 0.0,
                },
                "frame_id": "base_link",
                "pipeline": "pilz_industrial_motion_planner",
                "planner": "CIRC",
                "velocity_scale": 0.2,
                "acceleration_scale": 0.1,
                "mode": "plan_only",
            }
        },
    )


class MotionSequenceRequest(MotionCommon):
    """Последовательность сегментов ptp/lin/circ Pilz с проверкой blending.

    Требует pipeline pilz_industrial_motion_planner и planner SEQUENCE; frame_id
    обязателен, если хотя бы один сегмент задаёт pose. Для суставных сегментов
    joints содержит семь положений joint1…joint7 в радианах; пространственные
    цели — метры и KUKA ABC (ZYX) в радианах.
    """

    segments: list[SegmentRequest] = Field(
        ..., min_length=1, description="Сегменты последовательности ptp/lin/circ"
    )
    frame_id: str = Field(
        "",
        description=(
            "Система отсчёта декартовых сегментов (обязательна при наличии pose): "
            "base_link или world"
        ),
    )

    @model_validator(mode="after")
    def _check_frame(self):
        has_spatial = any(segment.goal_type == "pose" for segment in self.segments)
        if has_spatial and not str(self.frame_id or "").strip():
            raise ValueError(
                "Для пространственных сегментов последовательности обязателен frame_id"
            )
        return self

    model_config = ConfigDict(
        extra="forbid",
        json_schema_extra={
            "example": {
                "pipeline": "pilz_industrial_motion_planner",
                "planner": "SEQUENCE",
                "velocity_scale": 0.2,
                "acceleration_scale": 0.1,
                "mode": "plan_only",
                "segments": [
                    {
                        "motion": "ptp",
                        "goal_type": "joints",
                        "joints": [0.0, 0.0, 0.0, -0.3, 0.0, 0.3, 0.0],
                        "blend_radius": 0.0,
                    },
                    {
                        "motion": "ptp",
                        "goal_type": "joints",
                        "joints": [0.0, 0.0, 0.0, -1.57, 0.0, 1.57, 0.0],
                        "blend_radius": 0.0,
                    },
                ],
            }
        },
    )


class MotionParallelRequest(ApiModel):
    """Параллельный расчёт кандидатов для явно выбранных планировщиков.

    Возвращает HTTP 202 и task_id; победитель не выбирается, движения нет.
    planners содержит полные идентификаторы pipeline/planner_id, например
    pilz_industrial_motion_planner/PTP, ompl/RRTConnect, chomp/CHOMP.
    """

    planners: list[str] = Field(
        ...,
        min_length=1,
        description=(
            "Явные полные идентификаторы планировщиков pipeline/planner_id, "
            "например pilz_industrial_motion_planner/PTP или ompl/RRTConnect"
        ),
    )
    goal_type: Literal["joints", "pose", "named"] = Field(
        ..., description="Тип цели: joints, pose или named"
    )
    joints: Optional[list[float]] = Field(
        None,
        min_length=7,
        max_length=7,
        description="Цель суставов joint1…joint7 в радианах (рад)",
    )
    target: Optional[PoseInput] = Field(
        None, description="Декартова цель TCP: метры и углы KUKA ABC (ZYX) в радианах"
    )
    name: Optional[str] = Field(
        None, min_length=1, description="Имя именованной цели из SRDF или хранилища"
    )
    frame_id: Optional[str] = Field(
        None,
        min_length=1,
        description="Обязательная система отсчёта декартовой цели: base_link или world",
    )
    velocity_scale: float = Field(
        0.2, gt=0.0, le=1.0, description="Масштаб скорости в диапазоне (0, 1]"
    )
    acceleration_scale: float = Field(
        0.1, gt=0.0, le=1.0, description="Масштаб ускорения в диапазоне (0, 1]"
    )
    timeout: float = Field(0.0, ge=0.0, le=60.0, description="Таймаут кандидатов в секундах (0 — профиль)")

    @field_validator("planners")
    @classmethod
    def _check_planners(cls, values: list[str]) -> list[str]:
        cleaned = [str(item).strip() for item in values]
        if not cleaned or any(not item for item in cleaned):
            raise ValueError("Список планировщиков не должен содержать пустых значений")
        if any(item.lower() == "auto" for item in cleaned):
            raise ValueError("Автоматический выбор планировщика 'auto' запрещён")
        if len(set(cleaned)) != len(cleaned):
            raise ValueError("Список планировщиков содержит дубликаты")
        return cleaned

    @model_validator(mode="after")
    def _check_goal(self):
        if self.goal_type == "joints":
            if self.joints is None or len(self.joints) != 7:
                raise ValueError("Для цели joints требуется семь положений суставов")
        elif self.goal_type == "pose":
            if self.target is None:
                raise ValueError("Для цели pose требуется target")
            if not self.frame_id:
                raise ValueError("Для пространственной цели обязателен frame_id")
        else:
            if not self.name:
                raise ValueError("Для цели named требуется имя name")
        return self

    model_config = ConfigDict(
        extra="forbid",
        json_schema_extra={
            "example": {
                "planners": [
                    "pilz_industrial_motion_planner/PTP",
                    "ompl/RRTConnect",
                ],
                "goal_type": "joints",
                "joints": [0.0, 0.0, 0.0, -1.57, 0.0, 1.57, 0.0],
                "velocity_scale": 0.2,
                "acceleration_scale": 0.1,
                "timeout": 5.0,
            }
        },
    )


class ReasonRequest(ApiModel):
    """Необязательная русская причина операции."""

    reason: str = Field("", description="Причина операции для журнала Motion Manager")


class FKRequest(ApiModel):
    """Запрос прямой кинематики."""

    joints: Optional[list[float]] = Field(
        None, min_length=7, max_length=7, description="Положения суставов [рад]; пусто — текущие"
    )
    link_name: str = Field("tcp", description="Ссылка инструмента")
    frame_id: str = Field("base_link", description="Система отсчёта результата")
    check_collisions: bool = Field(False, description="Проверять коллизии состояния")


class IKRequest(ApiModel):
    """Запрос обратной кинематики."""

    target: PoseInput = Field(..., description="Целевая поза TCP")
    frame_id: str = Field(..., min_length=1, description="Система отсчёта цели")
    link_name: str = Field("tcp", description="Ссылка инструмента")
    use_seed: bool = Field(False, description="Использовать начальное приближение")
    seed_positions: Optional[list[float]] = Field(
        None, min_length=7, max_length=7, description="Начальные положения суставов [рад]"
    )
    timeout: float = Field(0.2, gt=0.0, le=10.0, description="Таймаут ИК [с]")
    check_collisions: bool = Field(True, description="Проверять коллизии решения")


class ReachabilityRequest(ApiModel):
    """Проверка достижимости декартовой цели или допустимости конфигурации."""

    target: Optional[PoseInput] = Field(None, description="Декартова цель для проверки ИК")
    joints: Optional[list[float]] = Field(
        None, min_length=7, max_length=7, description="Конфигурация суставов для проверки"
    )
    frame_id: Optional[str] = Field(
        None, min_length=1, description="Система отсчёта цели (обязательна для target)"
    )
    link_name: str = Field("tcp", description="Ссылка инструмента")
    check_collisions: bool = Field(True, description="Проверять коллизии")
    singularity_threshold: float = Field(
        0.0, ge=0.0, description="Порог сингулярности (0 — профиль)"
    )

    @model_validator(mode="after")
    def _check_input(self):
        if self.target is None and self.joints is None:
            raise ValueError("Передайте target или joints")
        if self.target is not None and self.joints is not None:
            raise ValueError("Передайте только target или только joints")
        if self.target is not None and not self.frame_id:
            raise ValueError("Для пространственной цели обязателен frame_id")
        return self


class JacobianRequest(ApiModel):
    """Запрос матрицы Якоби 6×7."""

    joints: list[float] = Field(
        ..., min_length=7, max_length=7, description="Положения суставов joint1…joint7 [рад]"
    )
    link_name: str = Field("tcp", description="Ссылка инструмента")
    reference_frame: str = Field("", description="Система отсчёта точки приложения")
    use_reference_point: bool = Field(False, description="Использовать точку приложения")
    reference_point: Optional[list[float]] = Field(
        None, min_length=3, max_length=3, description="Точка приложения [м]"
    )


class SingularityRequest(ApiModel):
    """Оценка сингулярности конфигурации."""

    joints: list[float] = Field(
        ..., min_length=7, max_length=7, description="Положения суставов joint1…joint7 [рад]"
    )
    link_name: str = Field("tcp", description="Ссылка инструмента")
    reference_frame: str = Field("", description="Система отсчёта точки приложения")
    use_reference_point: bool = Field(False, description="Использовать точку приложения")
    reference_point: Optional[list[float]] = Field(
        None, min_length=3, max_length=3, description="Точка приложения [м]"
    )
    singularity_threshold: float = Field(
        0.05, ge=0.0, description="Порог малого сингулярного числа"
    )


class TransformRequest(ApiModel):
    """Преобразование между фреймами при заданной конфигурации."""

    from_frame: str = Field(..., min_length=1, description="Исходный фрейм")
    to_frame: str = Field(..., min_length=1, description="Целевой фрейм")
    joints: Optional[list[float]] = Field(
        None, min_length=7, max_length=7, description="Конфигурация суставов; пусто — текущая"
    )


class ServoStartRequest(ApiModel):
    """Запуск сессии Servo под управлением Motion Manager."""

    stream_id: str = Field("", description="Идентификатор потока команд (пусто — сгенерировать)")
    timeout: float = Field(1.2, gt=0.0, le=2.0, description="Таймаут свежести команд [с]")
    source: str = Field("web:servo", description="Источник запроса для журнала")


class ServoCommandCommon(ApiModel):
    """Общие поля команды Servo."""

    stream_id: str = Field(..., min_length=1, description="Идентификатор потока Servo")
    sequence: int = Field(..., ge=0, description="Строго возрастающий порядковый номер команды")
    ttl: float = Field(0.5, gt=0.0, le=2.0, description="Срок действия команды [с]")


class ServoJointsRequest(ServoCommandCommon):
    """Команда Servo типом joints (JointJog)."""

    joint_names: list[str] = Field(..., min_length=1, description="Имена суставов")
    velocities: list[float] = Field(default_factory=list, description="Скорости суставов [рад/с]")
    displacements: list[float] = Field(default_factory=list, description="Смещения [рад]")
    duration: float = Field(0.0, ge=0.0, description="Длительность команды [с]")

    @model_validator(mode="after")
    def _check_lengths(self):
        if not self.velocities and not self.displacements:
            raise ValueError("Передайте velocities или displacements")
        if self.velocities and len(self.velocities) != len(self.joint_names):
            raise ValueError("Длина velocities должна совпадать с joint_names")
        if self.displacements and len(self.displacements) != len(self.joint_names):
            raise ValueError("Длина displacements должна совпадать с joint_names")
        return self


class ServoTwistRequest(ServoCommandCommon):
    """Команда Servo типом twist (скорость TCP)."""

    linear: Vector3Input = Field(..., description="Линейная скорость [м/с]")
    angular: Vector3Input = Field(..., description="Угловая скорость [рад/с]")
    frame_id: str = Field("base_link", description="Система отсчёта скорости")


class ServoPoseRequest(ServoCommandCommon):
    """Команда Servo типом pose (целевая поза TCP)."""

    target: PoseInput = Field(..., description="Целевая поза TCP")
    frame_id: str = Field(..., min_length=1, description="Система отсчёта цели")


class TrajectoryImportRequest(ApiModel):
    """Импорт траектории CSV или JSON в хранилище Motion Manager."""

    format: Literal["csv", "json"] = Field(..., description="Формат входных данных")
    content: str = Field(..., min_length=1, description="Содержимое CSV или JSON")
    source: str = Field("web:trajectory", description="Источник запроса для журнала")


class TrajectoryTransformRequest(ApiModel):
    """Сглаживание или перепараметризация версии траектории."""

    velocity_scale: float = Field(0.3, gt=0.0, le=1.0, description="Масштаб скорости в (0, 1]")
    acceleration_scale: float = Field(
        0.3, gt=0.0, le=1.0, description="Масштаб ускорения в (0, 1]"
    )
    source: str = Field("web:trajectory", description="Источник запроса для журнала")


class TrajectoryExecuteRequest(ApiModel):
    """Запрос исполнения сохранённой версии траектории."""

    mode: Literal["plan_only", "plan_and_execute"] = Field(
        "plan_and_execute", description="Режим исполнения траектории"
    )
    source: str = Field("web:trajectory", description="Источник запроса для журнала")


class SceneStampInput(ApiModel):
    """Метка времени измерения позы в часах ROS (sec и nanosec)."""

    sec: int = Field(
        0,
        ge=0,
        description="Секунды времени измерения позы; ноль — последнее доступное преобразование",
    )
    nanosec: int = Field(
        0,
        ge=0,
        le=999_999_999,
        description="Наносекунды времени измерения позы в диапазоне 0…999999999",
    )

    model_config = ConfigDict(
        extra="forbid",
        json_schema_extra={"example": {"sec": 0, "nanosec": 0}},
    )


class SceneObjectRequest(ApiModel):
    """Полное описание объекта сцены: форма, размеры, поза и учёт в коллизиях."""

    id: str = Field(
        "",
        description=(
            "Стабильный непустой идентификатор объекта; пусто для PUT — "
            "идентификатор берётся из пути запроса"
        ),
    )
    shape: Literal["box", "cylinder", "sphere"] = Field(
        ..., description="Форма объекта: box, cylinder или sphere"
    )
    dimensions: DimensionsInput = Field(
        ...,
        description=(
            "Размеры объекта в метрах: box (x, y, z), cylinder (диаметр X, диаметр Y, высота Z), "
            "sphere (равные диаметры X, Y, Z)"
        ),
    )
    pose: PoseInput = Field(
        ..., description="Поза центра объекта: метры и углы KUKA ABC (ZYX) в радианах"
    )
    frame_id: str = Field(
        "world",
        min_length=1,
        description=(
            "Система координат позы: world или кадр робота (например base_link); "
            "пустое значение не допускается, старые запросы без поля означают world"
        ),
    )
    stamp: SceneStampInput = Field(
        default_factory=SceneStampInput,
        description=(
            "Время измерения позы в часах ROS; нулевое время означает "
            "последнее доступное преобразование TF"
        ),
    )
    is_static: bool = Field(
        True,
        description="Признак статического объекта: True — неподвижен, False — подвержен физике",
    )
    collision_enabled: bool = Field(
        True,
        description=(
            "Учитывать объект в коллизиях MoveIt и физических контактах Gazebo; "
            "False сохраняет видимость объекта"
        ),
    )
    replace: bool = Field(
        False, description="Заменить существующий объект с тем же id при создании"
    )

    model_config = ConfigDict(
        extra="forbid",
        json_schema_extra={
            "example": {
                "id": "barrier_1",
                "shape": "box",
                "dimensions": {"x": 0.30, "y": 0.08, "z": 0.40},
                "pose": {
                    "x": 0.55,
                    "y": 0.12,
                    "z": 0.20,
                    "a": 0.0,
                    "b": 0.0,
                    "c": 0.0,
                },
                "frame_id": "base_link",
                "stamp": {"sec": 0, "nanosec": 0},
                "is_static": True,
                "collision_enabled": True,
                "replace": False,
            }
        },
    )


class SceneObjectPatchRequest(ApiModel):
    """Частичное изменение объекта сцены: задаются только изменяемые поля."""

    id: Optional[str] = Field(
        None,
        description=(
            "Идентификатор объекта для проверки; менять id запрещено — "
            "значение должно совпадать с идентификатором в пути"
        ),
    )
    shape: Optional[Literal["box", "cylinder", "sphere"]] = Field(
        None, description="Новая форма объекта: box, cylinder или sphere"
    )
    dimensions: Optional[DimensionsInput] = Field(
        None, description="Новые размеры объекта в метрах по локальным осям"
    )
    pose: Optional[PoseInput] = Field(
        None,
        description=(
            "Новая поза центра объекта: метры и углы KUKA ABC (ZYX) в радианах; "
            "применяется в кадре frame_id или world, если кадр не указан"
        ),
    )
    frame_id: Optional[str] = Field(
        None,
        min_length=1,
        description=(
            "Новая система координат позы: world или кадр робота (например base_link); "
            "пустое значение не допускается, изменяется только вместе с pose"
        ),
    )
    stamp: Optional[SceneStampInput] = Field(
        None,
        description=(
            "Время измерения позы в часах ROS; нулевое время означает "
            "последнее доступное преобразование TF; изменяется только вместе с pose"
        ),
    )
    is_static: Optional[bool] = Field(
        None, description="Новый признак статического объекта"
    )
    collision_enabled: Optional[bool] = Field(
        None,
        description=(
            "Новый признак учёта объекта в коллизиях MoveIt и контактах Gazebo; "
            "False сохраняет видимость объекта"
        ),
    )

    model_config = ConfigDict(
        extra="forbid",
        json_schema_extra={"example": {"collision_enabled": False}},
    )


class AttachRequest(ApiModel):
    """Захват объекта инструментом."""

    id: str = Field(..., min_length=1, description="Идентификатор объекта")
    link_name: str = Field("", description="Ссылка захвата (пусто — ссылка инструмента)")
    relative_pose: Optional[PoseInput] = Field(
        None, description="Поза объекта относительно ссылки"
    )
    use_relative_pose: bool = Field(False, description="Использовать relative_pose")

    @model_validator(mode="after")
    def _check_pose(self):
        if self.use_relative_pose and self.relative_pose is None:
            raise ValueError("При use_relative_pose требуется relative_pose")
        return self


class DetachRequest(ApiModel):
    """Освобождение объекта инструментом."""

    id: str = Field(..., min_length=1, description="Идентификатор объекта")


class CollisionRequest(ApiModel):
    """Проверка пути TCP на пересечение со сценой."""

    poses: list[PoseInput] = Field(..., min_length=1, description="Точки пути TCP")
    radius: float = Field(0.0, ge=0.0, description="Радиус сферы вокруг TCP [м]")
    expected_revision: int = Field(0, ge=0, description="Ожидаемая ревизия сцены (0 — не проверять)")
    expected_epoch: int = Field(0, ge=0, description="Ожидаемая эпоха мира (0 — не проверять)")


class SimulationSpeedRequest(ApiModel):
    """Положительный коэффициент скорости симуляции."""

    speed_factor: float = Field(..., gt=0.0, description="Положительный коэффициент скорости")


class SimulationStepRequest(ApiModel):
    """Одиночный физический такт симуляции."""

    steps: int = Field(1, ge=0, le=1, description="Число тактов (0 или 1)")


class PositionCreateRequest(ApiModel):
    """Создание пользовательской именованной позиции."""

    name: str = Field(..., min_length=1, description="Уникальное имя позиции")
    positions: list[float] = Field(
        ..., min_length=7, max_length=7, description="Положения joint1…joint7 [рад]"
    )
    group: str = Field("iiwa_arm", description="Группа планирования")
    description: str = Field("", description="Описание назначения позиции")


class PositionCaptureRequest(ApiModel):
    """Сохранение текущего измеренного положения суставов как именованной позиции."""

    name: str = Field(..., min_length=1, description="Имя новой пользовательской позиции")
    group: str = Field("iiwa_arm", description="Группа планирования")
    description: str = Field("", description="Описание назначения позиции")


class PositionUpdateRequest(ApiModel):
    """Изменение пользовательской именованной позиции."""

    positions: list[float] = Field(
        ..., min_length=7, max_length=7, description="Положения joint1…joint7 [рад]"
    )
    group: str = Field("", description="Группа планирования (пусто — сохранить)")
    description: str = Field("", description="Описание (пусто — сохранить)")


class CameraControlRequest(ApiModel):
    """Управление камерой."""

    points_enabled: Optional[bool] = Field(
        None, description="Необязательный флаг потока облака точек при включении"
    )


class BenchmarkRunRequest(ApiModel):
    """Запуск серии сравнения планировщиков без команд приводу."""

    planners: list[str] = Field(
        ..., min_length=1, description="Явный список планировщиков pipeline/planner_id"
    )
    goal_type: Literal["joints", "pose", "named"] = Field(
        ..., description="Единая цель серии: joints, pose или named"
    )
    joints: Optional[list[float]] = Field(
        None, min_length=7, max_length=7, description="Цель суставов [рад]"
    )
    target: Optional[PoseInput] = Field(None, description="Декартова цель TCP")
    name: Optional[str] = Field(None, min_length=1, description="Имя именованной цели")
    frame_id: Optional[str] = Field(
        None, min_length=1, description="Система отсчёта цели (обязательна для pose)"
    )
    repeats: int = Field(1, ge=1, le=20, description="Число повторов каждого планировщика")
    timeout: float = Field(0.0, ge=0.0, le=60.0, description="Таймаут запуска [с] (0 — профиль)")

    @field_validator("planners")
    @classmethod
    def _check_planners(cls, values: list[str]) -> list[str]:
        cleaned = [str(item).strip() for item in values]
        if not cleaned or any(not item for item in cleaned):
            raise ValueError("Список планировщиков не должен содержать пустых значений")
        if any(item.lower() == "auto" for item in cleaned):
            raise ValueError("Автоматический выбор планировщика 'auto' запрещён")
        if len(set(cleaned)) != len(cleaned):
            raise ValueError("Список планировщиков содержит дубликаты")
        return cleaned

    @model_validator(mode="after")
    def _check_goal(self):
        if self.goal_type == "joints":
            if self.joints is None or len(self.joints) != 7:
                raise ValueError("Для цели joints требуется семь положений суставов")
        elif self.goal_type == "pose":
            if self.target is None:
                raise ValueError("Для цели pose требуется target")
            if not self.frame_id:
                raise ValueError("Для пространственной цели обязателен frame_id")
        else:
            if not self.name:
                raise ValueError("Для цели named требуется имя name")
        return self


class TaskCancelRequest(ApiModel):
    """Запрос отмены задачи через единый останов Motion Manager."""

    reason: str = Field(
        "",
        description=(
            "Русская причина отмены; отмена выполняется контролируемым остановом "
            "Motion Manager, а не прямой командой контроллеру"
        ),
    )


class ExperimentTaskModel(ApiModel):
    """Одна технологическая задача эксперимента: старт и цель на снимке сцены.

    Углы и положения суставов заданы в радианах [рад], координаты и допуски — в метрах [м].
    """

    operation_id: str = Field("", description="Идентификатор технологической операции")
    case_id: str = Field("", description="Идентификатор варианта условий case_id")
    start: list[float] = Field(
        ..., min_length=7, max_length=7,
        description="Начальные положения joint1…joint7 [рад]",
    )
    goal: Optional[dict] = Field(None, description="Вложенная цель {type, joints|target|name, frame_id}")
    goal_type: Optional[Literal["joints", "pose", "named"]] = Field(
        None, description="Плоский тип цели: joints, pose или named"
    )
    joints: Optional[list[float]] = Field(
        None, min_length=7, max_length=7, description="Целевые положения joint1…joint7 [рад]"
    )
    target: Optional[PoseInput] = Field(None, description="Декартова цель TCP [м, рад]")
    name: Optional[str] = Field(None, min_length=1, description="Имя именованной цели")
    frame_id: Optional[str] = Field(
        None, min_length=1, description="Фрейм пространственной цели (обязателен для pose)"
    )
    expected_scene_version: Optional[str] = Field(
        None, description="Ожидаемая неизменяемая версия снимка сцены"
    )
    expected_revision: Optional[int] = Field(None, ge=0, description="Ожидаемая ревизия сцены")
    expected_epoch: Optional[int] = Field(None, ge=0, description="Ожидаемая эпоха мира")
    group_name: str = Field("iiwa_arm", description="Группа планирования")
    pose_link: str = Field("tool0", description="Ссылка инструмента/TCP")
    metadata: dict = Field(default_factory=dict, description="Дополнительные сведения задачи")

    @model_validator(mode="after")
    def _check_task_goal(self):
        if self.goal is not None and any(
            value is not None for value in (self.goal_type, self.joints, self.target, self.name, self.frame_id)
        ):
            raise ValueError("Нельзя одновременно задавать goal и плоские поля цели")
        if self.goal is None:
            if self.goal_type is None:
                raise ValueError("Не задан тип цели goal_type")
            if self.goal_type == "joints":
                if self.joints is None or len(self.joints) != 7:
                    raise ValueError("Для цели joints требуется семь положений суставов")
            elif self.goal_type == "pose":
                if self.target is None:
                    raise ValueError("Для цели pose требуется target")
                if not self.frame_id:
                    raise ValueError("Для пространственной цели pose обязателен frame_id")
            else:
                if not self.name:
                    raise ValueError("Для цели named требуется имя name")
        return self


class ExperimentRequestModel(ApiModel):
    """Запрос подготовки или запуска эксперимента без исполнения движения.

    Все длины в метрах, углы и положения суставов в радианах, время в секундах.
    Явные пары planners pipeline/planner_id обязательны; auto запрещён.
    """

    schema_version: str = Field("1", description="Версия контракта запроса эксперимента")
    tasks: Optional[list[ExperimentTaskModel]] = Field(
        None, min_length=1, description="Список задач эксперимента"
    )
    planners: Optional[list[str]] = Field(
        None,
        description="Явный список пар pipeline/planner_id (например ompl/RRTConnect)",
    )
    plan: Optional[dict] = Field(
        None, description="Готовый PreparedPlan из POST /validate для постановки"
    )
    repeats: int = Field(1, ge=1, description="Число внешних повторов каждого варианта")
    parameters: dict = Field(
        default_factory=dict,
        description="Общие параметры и параметры, адресованные парам pipeline/planner_id",
    )
    variants: Optional[list[dict]] = Field(
        None, description="Явный список наборов параметров"
    )
    grid: Optional[dict] = Field(
        None, description="Сетка значений факторов: ось → непустой список значений"
    )
    analysis: dict = Field(default_factory=dict, description="Настройки анализа")
    preparation_id: Optional[str] = Field(
        None, description="Идентификатор ранее подготовленного плана"
    )
    fingerprint: Optional[str] = Field(None, description="Ожидаемый отпечаток плана SHA-256")
    experiment_id: Optional[str] = Field(None, description="Желаемый идентификатор эксперимента")
    warmup: Optional[int] = Field(None, ge=0, description="Число прогревочных запусков")
    order_seed: Optional[int] = Field(
        None, description="Отдельное зерно перестановки порядка слотов"
    )
    parent_id: Optional[str] = Field(None, description="Родительский эксперимент")
    start: Optional[list[float]] = Field(
        None, min_length=7, max_length=7, description="Плоское стартовое состояние joint1…joint7 [рад]"
    )
    goal_type: Optional[Literal["joints", "pose", "named"]] = Field(
        None, description="Плоский тип цели единственной задачи"
    )
    joints: Optional[list[float]] = Field(
        None, min_length=7, max_length=7, description="Плоские целевые положения [рад]"
    )
    target: Optional[PoseInput] = Field(None, description="Плоская декартова цель TCP [м, рад]")
    name: str = Field("", description="Название эксперимента или имя именованной цели")
    frame_id: Optional[str] = Field(
        None, min_length=1, description="Фрейм пространственной цели (обязателен для pose)"
    )
    expected_scene_version: Optional[str] = Field(
        None, description="Ожидаемая версия снимка сцены"
    )
    expected_revision: Optional[int] = Field(None, ge=0, description="Ожидаемая ревизия сцены")
    expected_epoch: Optional[int] = Field(None, ge=0, description="Ожидаемая эпоха мира")
    operation_id: Optional[str] = Field(None, description="Идентификатор операции единственной задачи")
    case_id: Optional[str] = Field(None, description="Идентификатор условий единственной задачи")
    metadata: dict = Field(default_factory=dict, description="Метаданные эксперимента")
    description: str = Field("", description="Описание эксперимента")
    tags: list[str] = Field(default_factory=list, description="Теги эксперимента")

    @field_validator("planners")
    @classmethod
    def _check_planners(cls, values):
        if values is None:
            return values
        cleaned = [str(item).strip() for item in values]
        if not cleaned:
            raise ValueError("Список планировщиков не должен быть пустым")
        if any("/" not in item or item.count("/") != 1 for item in cleaned):
            raise ValueError("Каждый планировщик должен быть задан явной парой pipeline/planner_id")
        if any(part.strip().lower() == "auto" for item in cleaned for part in item.split("/")):
            raise ValueError("Автоматический выбор планировщика 'auto' запрещён")
        if len(set(cleaned)) != len(cleaned):
            raise ValueError("Список планировщиков содержит дубликаты")
        return cleaned

    @model_validator(mode="after")
    def _check_experiment_request(self):
        if self.variants is not None and self.grid is not None:
            raise ValueError("Нельзя одновременно задавать variants и grid")
        flat_fields = any(
            value is not None
            for value in (
                self.start, self.goal_type, self.joints, self.target,
            )
        )
        if self.tasks is not None and flat_fields:
            raise ValueError("Нельзя одновременно задавать tasks и плоские поля единственной задачи")
        if self.preparation_id is None and self.plan is None and not self.planners:
            raise ValueError("Не задан явный список планировщиков pipeline/planner_id")
        if self.tasks is None and self.preparation_id is None and self.plan is None:
            if self.start is None:
                raise ValueError("Не задано стартовое состояние start")
            if self.goal_type is None:
                raise ValueError("Для плоской задачи требуется тип цели goal_type")
            if self.goal_type == "pose" and not self.frame_id:
                raise ValueError("Для пространственной цели pose обязателен frame_id")
            if self.goal_type == "named" and not self.name:
                raise ValueError("Для цели named требуется имя name")
        return self

    model_config = ConfigDict(
        extra="forbid",
        json_schema_extra={
            "example": {
                "schema_version": "1",
                "tasks": [
                    {
                        "operation_id": "op_home_work",
                        "case_id": "case_a",
                        "start": [0.0, 0.2, -0.1, 0.3, 0.1, -0.2, 0.0],
                        "goal": {"type": "joints", "joints": [0.1, 0.3, -0.2, 0.4, 0.2, -0.1, 0.0]},
                    }
                ],
                "planners": ["ompl/RRTConnect"],
                "repeats": 2,
                "parameters": {"planning_budget_s": 2.0, "velocity_scaling": 0.4},
            }
        },
    )


class ExperimentValidateRequest(ApiModel):
    """Тело POST /validate: запрос подготовки либо ссылка на сохранённую подготовку."""

    request: Optional[ExperimentRequestModel] = Field(
        None, description="Полный запрос эксперимента"
    )
    preparation_id: Optional[str] = Field(
        None, description="Идентификатор сохранённой подготовки"
    )


class SceneSaveRequest(ApiModel):
    """Сохранение подтверждённой сцены в библиотеку."""

    name: str = Field(..., min_length=1, description="Имя сцены")
    description: str = Field("", description="Описание сцены")
    scene_id: Optional[str] = Field(None, description="Внутренний идентификатор сцены")
    snapshot: Optional[dict] = Field(
        None, description="Готовый подтверждённый снимок; при отсутствии фиксируется текущая сцена"
    )


class SceneVersionRequest(ApiModel):
    """Создание новой неизменяемой версии сцены."""

    description: str = Field("", description="Описание новой версии сцены")
    snapshot: Optional[dict] = Field(
        None, description="Подтверждённый снимок; при отсутствии фиксируется текущая сцена"
    )


class RepeatRequest(ApiModel):
    """Замены при повторе эксперимента из сохранённого шаблона."""

    planners: Optional[list[str]] = Field(
        None, min_length=1, description="Новый явный список pipeline/planner_id"
    )
    repeats: Optional[int] = Field(None, ge=1, description="Новое число повторов")
    parameters: Optional[dict] = Field(None, description="Замены параметров")
    variants: Optional[list[dict]] = Field(None, description="Новый список вариантов")
    grid: Optional[dict] = Field(None, description="Новая сетка факторов")
    analysis: Optional[dict] = Field(None, description="Настройки анализа")
    name: Optional[str] = Field(None, description="Название нового эксперимента")
    description: Optional[str] = Field(None, description="Описание нового эксперимента")
    tags: Optional[list[str]] = Field(None, description="Теги нового эксперимента")
    metadata: Optional[dict] = Field(None, description="Метаданные нового эксперимента")
    expected_scene_version: Optional[str] = Field(
        None, description="Новая архивная версия сцены для повтора"
    )

    @field_validator("planners")
    @classmethod
    def _check_repeat_planners(cls, values):
        if values is None:
            return values
        cleaned = [str(item).strip() for item in values]
        if any(item.count("/") != 1 or "auto" in [p.lower() for p in item.split("/")] for item in cleaned):
            raise ValueError("Планировщики повтора должны быть явными парами pipeline/planner_id без auto")
        if len(set(cleaned)) != len(cleaned):
            raise ValueError("Список планировщиков содержит дубликаты")
        return cleaned

    @model_validator(mode="after")
    def _check_repeat_variants(self):
        if self.variants is not None and self.grid is not None:
            raise ValueError("Нельзя одновременно задавать variants и grid")
        return self


class ResumeRequest(ApiModel):
    """Продолжение эксперимента с проверкой отпечатка условий."""

    expected_fingerprint: Optional[str] = Field(
        None, description="Ожидаемый SHA-256 отпечаток условий"
    )
    overrides: Optional[dict] = Field(
        None, description="Замены условий запрещены; передача непустого объекта отклоняется"
    )


class CaptureSelectRequest(ApiModel):
    """Выбор конкретного предпросмотра из сеанса захвата."""

    item_index: Optional[int] = Field(None, ge=0, description="Индекс предпросмотра в сеансе")
    item_id: Optional[str] = Field(None, description="Идентификатор предпросмотра")
    publisher: Optional[str] = Field(
        None, description="Явный издатель при нескольких издателях в сеансе"
    )


class ImportSourceRequest(ApiModel):
    """Импорт внешнего JSON/CSV источника без исполнения движения."""

    content: Optional[str] = Field(None, description="Текстовое содержимое CSV или JSON (UTF-8)")
    content_base64: Optional[str] = Field(None, description="Содержимое файла в base64")
    format: Optional[Literal["json", "csv"]] = Field(None, description="Формат файла")
    origin: str = Field("upload", description="Происхождение файла")
    kind: str = Field("import", description="Тип источника")
    analysis_scene: Optional[dict] = Field(
        None, description="Отдельная сцена последующего анализа"
    )
    origin_scene: Optional[dict] = Field(None, description="Сцена происхождения траектории")
    metadata: Optional[dict] = Field(None, description="Дополнительные сведения")

    @model_validator(mode="after")
    def _check_content(self):
        if self.content is None and self.content_base64 is None:
            raise ValueError("Требуется content или content_base64")
        return self


class SweptVolumeSettings(ApiModel):
    """Настройки опционального расчёта объёма движения в analysis.settings.

    При отсутствии блока расчёт выключен. Шаги задаются в метрах и радианах,
    начало сетки — три конечные координаты в метрах в кадре анализа.
    """

    enabled: bool = Field(
        False,
        description="Явное включение расчёта объёма движения (по умолчанию выключен)",
    )
    voxel_size_m: float = Field(
        0.01,
        gt=0.0,
        description="Шаг воксельной сетки в метрах, положительное конечное число",
    )
    origin_m: list[float] = Field(
        default_factory=lambda: [0.0, 0.0, 0.0],
        min_length=3,
        max_length=3,
        description="Начало сетки в метрах: ровно три конечные координаты в кадре анализа",
    )
    max_joint_step_rad: float = Field(
        0.01,
        gt=0.0,
        description="Максимальный шаг интерполяции суставов в радианах, положительное число",
    )
    limits: Optional[dict] = Field(
        None,
        description=(
            "Защитные пределы: max_poses, max_cells, max_checks, max_time_s; "
            "проверяются до выделения памяти"
        ),
    )

    @field_validator("voxel_size_m", "max_joint_step_rad")
    @classmethod
    def _check_positive(cls, value: float, info) -> float:
        number = _finite(value, info.field_name)
        if number <= 0.0:
            raise ValueError(f"Поле '{info.field_name}' должно быть положительным конечным числом")
        return number

    @field_validator("origin_m")
    @classmethod
    def _check_origin(cls, value: list[float]) -> list[float]:
        if len(value) != 3:
            raise ValueError("Поле 'origin_m' должно содержать ровно три конечные координаты в метрах")
        return [_finite(float(item), f"origin_m[{index}]") for index, item in enumerate(value)]


class AnalyzeRequest(ApiModel):
    """Запрос анализа сохранённых попыток или внешних источников."""

    source_ids: Optional[list[str]] = Field(
        None, min_length=1, description="Идентификаторы попыток run_id и/или источников"
    )
    run_ids: Optional[list[str]] = Field(
        None, min_length=1, description="Псевдоним source_ids для попыток"
    )
    settings: dict = Field(
        default_factory=dict,
        description=(
            "Настройки и пороги анализа; settings.swept_volume опционально включает объём "
            "движения: enabled, voxel_size_m [м], origin_m [м, 3], max_joint_step_rad [рад], limits"
        ),
        json_schema_extra={
            "description": (
                "Настройки анализа. settings.swept_volume: enabled (явное включение, "
                "по умолчанию false), voxel_size_m > 0 [м], origin_m (ровно 3 координаты [м]), "
                "max_joint_step_rad > 0 [рад], limits (max_poses, max_cells, max_checks, max_time_s)."
            ),
            "properties": {
                "swept_volume": {
                    "type": "object",
                    "description": "Опциональная воксельная оценка объёма движения",
                    "properties": {
                        "enabled": {"type": "boolean", "default": False, "description": "Явное включение расчёта объёма"},
                        "voxel_size_m": {"type": "number", "exclusiveMinimum": 0, "default": 0.01, "description": "Шаг сетки в метрах"},
                        "origin_m": {
                            "type": "array", "minItems": 3, "maxItems": 3,
                            "items": {"type": "number"},
                            "default": [0.0, 0.0, 0.0],
                            "description": "Начало сетки: три конечные координаты в метрах",
                        },
                        "max_joint_step_rad": {"type": "number", "exclusiveMinimum": 0, "default": 0.01, "description": "Максимальный шаг суставов в радианах"},
                        "limits": {"type": "object", "description": "Защитные пределы max_poses, max_cells, max_checks, max_time_s"},
                    },
                },
                "clearance_thresholds": {
                    "type": "array", "items": {"type": "number"},
                    "description": "Пороги зазоров в метрах",
                },
                "retime": {"type": "object", "description": "Повторная нормализация TOTG без планирования"},
            },
        },
    )
    analysis_id: Optional[str] = Field(None, description="Идентификатор анализа")
    parent_id: Optional[str] = Field(None, description="Родительский анализ")
    experiment_id: Optional[str] = Field(None, description="Связь с экспериментом")
    series_id: Optional[str] = Field(None, description="Связь с серией")

    @model_validator(mode="after")
    def _check_sources(self):
        if not self.source_ids and not self.run_ids:
            raise ValueError("Укажите source_ids или run_ids")
        settings = self.settings if isinstance(self.settings, dict) else {}
        if "swept_volume" in settings:
            raw = settings.get("swept_volume")
            if not isinstance(raw, dict):
                raise ValueError("settings.swept_volume должен быть объектом")
            allowed = {
                "enabled", "voxel_size_m", "origin_m", "max_joint_step_rad",
                "limits", "max_poses", "max_cells", "max_checks", "max_time_s",
            }
            unknown = set(raw) - allowed
            if unknown:
                raise ValueError(
                    "Неизвестные поля settings.swept_volume: " + ", ".join(sorted(unknown))
                )
            try:
                from iiwa_planning.experiments.motion import normalize_swept_volume_settings

                normalized = normalize_swept_volume_settings(settings)
            except Exception as exc:
                raise ValueError(str(getattr(exc, "message", exc))) from exc
            self.settings = {
                **settings,
                "swept_volume": {
                    "enabled": bool(raw.get("enabled", False)),
                    "voxel_size_m": normalized["voxel_size_m"],
                    "origin_m": list(normalized["origin_m"]),
                    "max_joint_step_rad": normalized["max_joint_step_rad"],
                    "limits": dict(normalized["limits"]),
                },
            }
        return self

    model_config = ConfigDict(
        extra="forbid",
        json_schema_extra={
            "example": {
                "source_ids": ["run_001"],
                "settings": {
                    "clearance_thresholds": [0.05],
                    "swept_volume": {
                        "enabled": True,
                        "voxel_size_m": 0.01,
                        "origin_m": [0.0, 0.0, 0.0],
                        "max_joint_step_rad": 0.01,
                    },
                },
            }
        },
    )


class VisualizeRequest(ApiModel):
    """Повторный показ сохранённой траектории в RViz без исполнения."""

    version: Literal["raw", "normalized"] = Field(
        "raw", description="Версия траектории: raw или normalized"
    )
    speed_factor: float = Field(
        1.0, gt=0.0, le=10.0, description="Коэффициент скорости анимации (0,5 удваивает длительность)"
    )
    repeat: bool = Field(False, description="Повторять показ")
    show_tcp: bool = Field(False, description="Показать отдельные маркеры пути TCP")

    @field_validator("speed_factor")
    @classmethod
    def _check_speed(cls, value: float) -> float:
        return _finite(value, "speed_factor")
