"""Каталог параметров планировщиков и проверка их применимости.

Модуль разделяет параметры запроса MoveIt, настройки плагина, параметризации
TOTG и анализа. Он не читает произвольные параметры ROS и не разрешает
подмену чужих полей значениями профиля без явного указания источника.
"""

from __future__ import annotations

import copy
import math
from dataclasses import dataclass, field
from typing import Any, Optional

from .contracts import ExperimentError, MISSING


# Версии установленных плагинов MoveIt 2.12.4 / OMPL 1.7.0.
SUPPORTED_PLUGIN_VERSIONS = {
    "ompl": {"1.7.0", "1.7", "2.12.4"},
    "ompl_interface/OMPLPlanner": {"1.7.0", "1.7", "2.12.4"},
    "chomp": {"2.12.4", "2.12", "1.0.0"},
    "chomp_interface/CHOMPPlanner": {"2.12.4", "2.12", "1.0.0"},
    "stomp": {"2.12.4", "2.12", "1.0.0"},
    "stomp_moveit/StompPlanner": {"2.12.4", "2.12", "1.0.0"},
    "pilz_industrial_motion_planner": {"2.12.4", "2.12", "1.0.0"},
    "pilz": {"2.12.4", "2.12", "1.0.0"},
}

PIPELINE_PLUGINS = {
    "ompl": "ompl_interface/OMPLPlanner",
    "chomp": "chomp_interface/CHOMPPlanner",
    "stomp": "stomp_moveit/StompPlanner",
    "pilz_industrial_motion_planner": "pilz_industrial_motion_planner",
    "pilz": "pilz_industrial_motion_planner",
}

# Зарегистрированные планировщики OMPL из ompl_planning.yaml.
OMPL_PLANNERS = {
    "AnytimePathShortening", "SBL", "EST", "LBKPIECE", "BKPIECE", "KPIECE",
    "RRT", "RRTConnect", "RRTstar", "TRRT", "PRM", "PRMstar", "FMT",
    "BFMT", "PDST", "STRIDE", "BiTRRT", "LBTRRT", "BiEST", "ProjEST",
    "LazyPRM", "LazyPRMstar", "SPARS", "SPARStwo", "LazyRRT",
}

# Алгоритмы, у которых поле range фактически читается плагином OMPL.
OMPL_RANGE_PLANNERS = {
    "SBL", "EST", "LBKPIECE", "BKPIECE", "KPIECE", "RRT", "RRTConnect",
    "RRTstar", "TRRT", "STRIDE", "BiTRRT", "LBTRRT", "BiEST", "ProjEST",
    "LazyRRT",
}

# Планировщики Pilz имеют собственный набор параметров движения.
PILZ_PLANNERS = {"PTP", "LIN", "CIRC"}

_VERIFICATION_YAML_ONLY = "сверка параметра узла после инициализации плагина"
_VERIFICATION_NONE = "не подтверждается без фактического чтения из плагина"


@dataclass
class ParameterSpec:
    """Описание одного разрешённого параметра эксперимента."""

    name: str
    purpose: str
    scope: str
    value_type: str
    unit: str = ""
    minimum: Optional[float] = None
    maximum: Optional[float] = None
    exclusive_minimum: bool = False
    enum: list[str] = field(default_factory=list)
    dependencies: list[str] = field(default_factory=list)
    profile_value: Any = None
    auto_semantics: str = ""
    editable: bool = True
    verification: str = _VERIFICATION_YAML_ONLY
    supported: bool = True
    support_reason: str = ""
    required: bool = False

    def to_dict(self) -> dict:
        """Сериализуемый вид поля каталога с явными единицами и границами."""
        range_payload = None
        if self.minimum is not None or self.maximum is not None:
            range_payload = {
                "min": self.minimum,
                "max": self.maximum,
                "exclusive_min": bool(self.exclusive_minimum),
            }
        return {
            "name": self.name,
            "purpose": self.purpose,
            "scope": self.scope,
            "type": self.value_type,
            "unit": self.unit,
            "range": range_payload,
            "enum": list(self.enum),
            "dependencies": list(self.dependencies),
            "profile_value": copy.deepcopy(self.profile_value),
            "auto_semantics": self.auto_semantics,
            "editable": bool(self.editable),
            "verification": self.verification,
            "supported": bool(self.supported),
            "support_reason": self.support_reason,
            "required": bool(self.required),
        }


def _common_specs(profile: Optional[dict]) -> list[ParameterSpec]:
    """Общие параметры запроса, бюджета, TOTG и анализа."""
    p = profile or {}
    return [
        ParameterSpec(
            "velocity_scaling", "Масштаб максимальной скорости от лимитов MoveIt",
            "moveit_request", "float", "доля", 0.0, 1.0, True, profile_value=p.get("velocity_scaling"),
            auto_semantics="0 не означает отсутствие значения: масштаб должен быть в (0;1]",
            verification="сверка параметров запроса MoveIt и фактических производных",
        ),
        ParameterSpec(
            "acceleration_scaling", "Масштаб максимального ускорения от лимитов MoveIt",
            "moveit_request", "float", "доля", 0.0, 1.0, True, profile_value=p.get("acceleration_scaling"),
            auto_semantics="0 не означает отсутствие значения: масштаб должен быть в (0;1]",
            verification="сверка параметров запроса MoveIt и фактических производных",
        ),
        ParameterSpec(
            "planning_budget_s", "Бюджет времени MoveIt plan на один вызов",
            "moveit_request", "float", "с", 0.0, None, True, profile_value=p.get("planning_time_s"),
            auto_semantics="явный бюджет не заменяется внутренним лимитом плагина",
            verification="сверка PlanRequestParameters.planning_time после инициализации",
        ),
        ParameterSpec(
            "planning_time_s", "Псевдоним бюджета планирования MoveIt",
            "moveit_request", "float", "с", 0.0, None, True, profile_value=p.get("planning_time_s"),
            auto_semantics="явное значение сохраняется отдельно от timeout_s",
        ),
        ParameterSpec(
            "timeout_s", "Внешний таймаут процесса-планировщика",
            "worker", "float", "с", 0.0, None, True, profile_value=p.get("timeout_s"),
            auto_semantics="останов процесса не равен внутреннему таймауту MoveIt",
        ),
        ParameterSpec(
            "planning_attempts", "Число внутренних вызовов MoveIt plan в одном наблюдении",
            "moveit_request", "int", "", 1.0, 100.0, False, profile_value=p.get("planning_attempts"),
            auto_semantics="внутренние попытки не увеличивают число внешних наблюдений",
            verification="сверка PlanRequestParameters.planning_attempts",
        ),
        ParameterSpec(
            "discretization_step_s", "Шаг временной сетки TOTG",
            "totg", "float", "с", 0.0, None, True, profile_value=p.get("discretization_step_s"),
            auto_semantics="шаг параметризации не подменяет измеренное время",
        ),
        ParameterSpec(
            "path_tolerance_rad", "Допуск отклонения параметризованного пути",
            "totg", "float", "рад", 0.0, None, True, profile_value=p.get("path_tolerance_rad"),
        ),
        ParameterSpec(
            "clearance_threshold_m", "Порог зазора для доли времени и точек",
            "analysis", "float", "м", 0.0, None, True, profile_value=p.get("clearance_threshold_m", 0.05),
        ),
        ParameterSpec(
            "joint_position_tolerance_rad", "Допуск ошибки по суставам",
            "analysis", "float", "рад", 0.0, None, True, profile_value=p.get("joint_position_tolerance_rad", 0.01),
        ),
        ParameterSpec(
            "position_tolerance_m", "Допуск точности положения TCP",
            "analysis", "float", "м", 0.0, None, True, profile_value=p.get("position_tolerance_m", 0.001),
        ),
        ParameterSpec(
            "orientation_tolerance_rad", "Допуск точности ориентации TCP",
            "analysis", "float", "рад", 0.0, None, True, profile_value=p.get("orientation_tolerance_rad", 0.01),
        ),
        ParameterSpec(
            "seed", "Зерно генератора случайных чисел планировщика",
            "plugin", "int", "", None, None, False, profile_value=None,
            auto_semantics="отсутствие поля означает отсутствие запроса зерна, а не ноль",
            verification="подтверждается только плагином, умеющим читать и сообщать зерно",
        ),
        ParameterSpec(
            "range", "Дальность расширения OMPL; 0 — автоматическое значение плагина",
            "plugin", "float", "", 0.0, None, False, profile_value=p.get("range"),
            auto_semantics="отсутствие range и явный range=0 различаются; range=0 означает автоматический режим",
            verification="проверка значения planner_config после инициализации OMPL",
        ),
    ]


def _chomp_specs(profile: Optional[dict]) -> list[ParameterSpec]:
    p = profile or {}
    return [
        ParameterSpec("max_iterations", "Максимум итераций CHOMP", "plugin", "int", "", 1.0, 100000.0, False, profile_value=p.get("max_iterations"), verification="сверка параметра CHOMP после инициализации плагина"),
        ParameterSpec("max_iterations_after_collision_free", "Дополнительные итерации после исчезновения коллизий", "plugin", "int", "", 0.0, 100000.0, False, profile_value=p.get("max_iterations_after_collision_free")),
        ParameterSpec("smoothness_cost_weight", "Вес гладкости CHOMP", "plugin", "float", "", 0.0, None, False, profile_value=p.get("smoothness_cost_weight")),
        ParameterSpec("obstacle_cost_weight", "Вес препятствий CHOMP", "plugin", "float", "", 0.0, None, False, profile_value=p.get("obstacle_cost_weight")),
        ParameterSpec("learning_rate", "Шаг обучения CHOMP", "plugin", "float", "", 0.0, None, True, profile_value=p.get("learning_rate")),
        ParameterSpec("ridge_factor", "Регуляризация CHOMP", "plugin", "float", "", 0.0, None, True, profile_value=p.get("ridge_factor")),
        ParameterSpec("collision_threshold", "Порог столкновений CHOMP", "plugin", "float", "м", 0.0, None, False, profile_value=p.get("collision_threshold")),
        ParameterSpec("planning_time_limit", "Внутренний лимит времени CHOMP", "plugin", "float", "с", 0.0, None, True, profile_value=p.get("planning_time_limit"), dependencies=["planning_budget_s"]),
        ParameterSpec("trajectory_initialization_method", "Метод начальной траектории CHOMP", "plugin", "enum", "", enum=["quintic-spline", "linear", "cubic", "fillTrajectory"], profile_value=p.get("trajectory_initialization_method")),
    ]


def _stomp_specs(profile: Optional[dict]) -> list[ParameterSpec]:
    p = profile or {}
    return [
        ParameterSpec("num_timesteps", "Число временных шагов STOMP", "plugin", "int", "", 1.0, 10000.0, False, profile_value=p.get("num_timesteps")),
        ParameterSpec("num_iterations", "Число итераций STOMP", "plugin", "int", "", 1.0, 100000.0, False, profile_value=p.get("num_iterations")),
        ParameterSpec("num_iterations_after_valid", "Итерации после получения валидного пути", "plugin", "int", "", 0.0, 100000.0, False, profile_value=p.get("num_iterations_after_valid")),
        ParameterSpec("num_rollouts", "Число выборочных траекторий на итерацию", "plugin", "int", "", 1.0, 100000.0, False, profile_value=p.get("num_rollouts"), dependencies=["max_rollouts"]),
        ParameterSpec("max_rollouts", "Предел числа траекторий", "plugin", "int", "", 1.0, 100000.0, False, profile_value=p.get("max_rollouts"), dependencies=["num_rollouts"]),
        ParameterSpec("exponentiated_cost_sensitivity", "Чувствительность экспоненты стоимости", "plugin", "float", "", 0.0, 10.0, False, profile_value=p.get("exponentiated_cost_sensitivity")),
        ParameterSpec("control_cost_weight", "Вес управляющих затрат STOMP", "plugin", "float", "", 0.0, None, False, profile_value=p.get("control_cost_weight")),
        ParameterSpec("delta_t", "Шаг времени STOMP", "plugin", "float", "с", 0.0, None, True, profile_value=p.get("delta_t")),
    ]


def _pilz_specs(profile: Optional[dict]) -> list[ParameterSpec]:
    p = profile or {}
    return [
        ParameterSpec("velocity_scaling", "Масштаб скорости для Pilz", "moveit_request", "float", "доля", 0.0, 1.0, True, profile_value=p.get("velocity_scaling")),
        ParameterSpec("acceleration_scaling", "Масштаб ускорения для Pilz", "moveit_request", "float", "доля", 0.0, 1.0, True, profile_value=p.get("acceleration_scaling")),
    ]


@dataclass
class ParameterCatalog:
    """Каталог параметров одной пары pipeline/planner_id и версии."""

    pipeline: str
    planner_id: str
    version: str
    plugin: str
    parameters: dict[str, ParameterSpec]
    available: bool = True
    reason: str = ""

    def to_dict(self) -> dict:
        return {
            "pipeline": self.pipeline,
            "planner_id": self.planner_id,
            "version": self.version,
            "plugin": self.plugin,
            "available": self.available,
            "reason": self.reason,
            "parameters": {name: spec.to_dict() for name, spec in self.parameters.items()},
        }

    def __getitem__(self, key: str) -> Any:
        return self.to_dict()[key]

    def get(self, key: str, default: Any = None) -> Any:
        return self.to_dict().get(key, default)


def _normalize_pipeline(pipeline: str) -> str:
    """Приводит известный псевдоним конвейера к каноническому имени."""
    text = str(pipeline or "").strip()
    if text == "pilz":
        return "pilz_industrial_motion_planner"
    return text


def _supported_version(pipeline: str, plugin: str, version: Optional[str]) -> tuple[bool, str]:
    """Проверяет версию установленного плагина по реестру версий."""
    if not version:
        return True, ""
    text = str(version).strip()
    known = SUPPORTED_PLUGIN_VERSIONS.get(pipeline) or SUPPORTED_PLUGIN_VERSIONS.get(plugin)
    if known is None:
        return False, f"Неизвестный плагин '{plugin}' для версии {text}"
    if text not in known:
        return False, f"Версия плагина '{version}' не подтверждена реестром; поддержка не установлена"
    return True, ""


def _masked_spec(name: str, purpose: str, scope: str, reason: str) -> ParameterSpec:
    """Возвращает явно неподдерживаемую запись каталога."""
    return ParameterSpec(
        name=name,
        purpose=purpose,
        scope=scope,
        value_type="unknown",
        supported=False,
        support_reason=reason,
        verification="недоступно: параметр не подтверждён установленной версией",
    )


def catalog(
    pipeline: str,
    planner_id: str,
    version: Optional[str] = None,
    *,
    profile: Optional[dict] = None,
    plugin: Optional[str] = None,
) -> dict:
    """Возвращает каталог параметров для пары pipeline/planner_id и версии.

    Наличие поля в YAML не считается подтверждением поддержки: для каждой
    записи опубликованы статус поддержки, способ проверки, тип и диапазон.
    """
    canonical_pipeline = _normalize_pipeline(pipeline)
    planner = str(planner_id or "").strip()
    version_text = str(version or "").strip()
    plugin_name = str(plugin or PIPELINE_PLUGINS.get(canonical_pipeline, "") or "")
    available = bool(plugin_name)
    reason = ""
    if canonical_pipeline not in PIPELINE_PLUGINS:
        available = False
        reason = f"Неизвестный конвейер планирования: {pipeline}"
    if canonical_pipeline == "ompl":
        if planner not in OMPL_PLANNERS:
            available = False
            reason = f"Планировщик '{planner}' не найден в профиле OMPL"
    elif canonical_pipeline == "chomp":
        if planner != "CHOMP":
            available = False
            reason = f"Планировщик '{planner}' не поддерживается CHOMP"
    elif canonical_pipeline == "stomp":
        if planner != "STOMP":
            available = False
            reason = f"Планировщик '{planner}' не поддерживается STOMP"
    elif canonical_pipeline == "pilz_industrial_motion_planner":
        upper = planner.upper()
        if upper not in PILZ_PLANNERS:
            available = False
            reason = f"Планировщик '{planner}' не поддерживается Pilz Industrial Motion"
        else:
            planner = upper
    version_ok, version_reason = _supported_version(canonical_pipeline, plugin_name, version_text)
    if not version_ok:
        available = False
        reason = version_reason
    parameters: dict[str, ParameterSpec] = {}
    if canonical_pipeline == "pilz_industrial_motion_planner":
        for spec in _pilz_specs(profile):
            parameters[spec.name] = spec
    else:
        for spec in _common_specs(profile):
            if spec.name == "range" and canonical_pipeline != "ompl":
                parameters[spec.name] = _masked_spec(
                    spec.name,
                    spec.purpose,
                    spec.scope,
                    f"Поле range принадлежит OMPL и не поддерживается плагином '{plugin_name}'",
                )
                continue
            if spec.name == "range" and canonical_pipeline == "ompl" and planner not in OMPL_RANGE_PLANNERS:
                parameters[spec.name] = _masked_spec(
                    spec.name,
                    spec.purpose,
                    spec.scope,
                    f"Планировщик OMPL '{planner}' не читает поле range",
                )
                continue
            parameters[spec.name] = spec
        if canonical_pipeline == "chomp":
            for spec in _chomp_specs(profile):
                parameters[spec.name] = spec
        elif canonical_pipeline == "stomp":
            for spec in _stomp_specs(profile):
                parameters[spec.name] = spec
    if not available:
        for name, spec in list(parameters.items()):
            if spec.supported:
                spec.supported = False
                spec.support_reason = reason
    result = ParameterCatalog(
        pipeline=canonical_pipeline,
        planner_id=planner,
        version=version_text,
        plugin=plugin_name,
        parameters=parameters,
        available=available,
        reason=reason,
    )
    return result.to_dict()


def _is_allowed_ros_name(name: str) -> bool:
    """Запрещает произвольные имена параметров ROS и пути."""
    text = str(name)
    if not text or text.startswith("~") or "/" in text or "\\" in text:
        return False
    if "." in text or text.startswith("ros__parameters") or text in {
        "use_sim_time", "robot_description", "robot_description_semantic",
    }:
        return False
    return all(ch.isalnum() or ch == "_" for ch in text)


def _check_value(spec: ParameterSpec, value: Any, field_name: str) -> Any:
    """Проверяет тип и границы значения параметра."""
    if spec.value_type == "int":
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ExperimentError("INVALID_PARAMETER_TYPE", f"Параметр '{field_name}' должен быть целым числом", field_name)
        if isinstance(value, float) and not value.is_integer():
            raise ExperimentError("INVALID_PARAMETER_TYPE", f"Параметр '{field_name}' должен быть целым числом", field_name)
        result: Any = int(value)
    elif spec.value_type == "float":
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ExperimentError("INVALID_PARAMETER_TYPE", f"Параметр '{field_name}' должен быть числом", field_name)
        result = float(value)
        if not math.isfinite(result):
            raise ExperimentError("INVALID_PARAMETER_VALUE", f"Параметр '{field_name}' должен быть конечным числом", field_name)
    elif spec.value_type == "enum":
        result = str(value)
        if result not in spec.enum:
            raise ExperimentError(
                "INVALID_PARAMETER_VALUE",
                f"Параметр '{field_name}' должен быть одним из: {', '.join(spec.enum)}",
                field_name,
            )
    else:
        result = value
    if isinstance(result, (int, float)) and not isinstance(result, bool):
        if spec.minimum is not None:
            if (spec.exclusive_minimum and result <= spec.minimum) or (not spec.exclusive_minimum and result < spec.minimum):
                relation = ">" if spec.exclusive_minimum else ">="
                raise ExperimentError(
                    "PARAMETER_OUT_OF_RANGE",
                    f"Параметр '{field_name}' должен быть {relation} {spec.minimum}",
                    field_name,
                )
        if spec.maximum is not None and result > spec.maximum:
            raise ExperimentError(
                "PARAMETER_OUT_OF_RANGE",
                f"Параметр '{field_name}' должен быть <= {spec.maximum}",
                field_name,
            )
    return result


def _alias_requested(requested: dict) -> dict:
    """Нормализует псевдоним planning_time_s в planning_budget_s, сохраняя оба."""
    result = dict(requested or {})
    if "planning_time_s" in result and "planning_budget_s" not in result:
        result["planning_budget_s"] = result["planning_time_s"]
    if "planning_budget_s" in result and "planning_time_s" not in result:
        result["planning_time_s"] = result["planning_budget_s"]
    if "planning_time_s" in result and "planning_budget_s" in result:
        if float(result["planning_time_s"]) != float(result["planning_budget_s"]):
            raise ExperimentError(
                "CONFLICTING_PARAMETERS",
                "Поля planning_time_s и planning_budget_s задают разные значения",
                "parameters.planning_time_s",
            )
    return result


def resolve_parameters(
    pipeline: str,
    planner_id: str,
    version: Optional[str],
    requested: Optional[dict],
    *,
    profile: Optional[dict] = None,
    strict: bool = True,
) -> dict:
    """Сопоставляет запрос, профиль и каталог, не подменяя отсутствие нулём.

    Возвращает запись по каждому параметру с полями ``requested_present``,
    ``requested``, ``source``, ``effective``, ``scope``, ``supported`` и
    ``verification``. Неизвестные и неподтверждённые параметры в строгом
    режиме отклоняются до запуска.
    """
    requested_raw = dict(requested or {})
    if "parameters" in requested_raw and isinstance(requested_raw["parameters"], dict):
        requested_raw = dict(requested_raw["parameters"])
    for key in requested_raw:
        if not _is_allowed_ros_name(key):
            raise ExperimentError(
                "ARBITRARY_ROS_PARAMETER",
                f"Произвольный параметр ROS '{key}' запрещён; допускаются только поля каталога",
                f"parameters.{key}",
            )
    requested_norm = _alias_requested(requested_raw)
    info = catalog(pipeline, planner_id, version, profile=profile)
    parameters = info["parameters"]
    if not info["available"] and strict:
        raise ExperimentError(
            "PLANNER_NOT_AVAILABLE",
            info["reason"] or f"Планировщик '{pipeline}/{planner_id}' недоступен",
            "planners",
        )
    result: dict[str, dict] = {}
    for key in requested_norm:
        if key not in parameters:
            raise ExperimentError(
                "UNKNOWN_PARAMETER",
                f"Параметр '{key}' не принадлежит каталогу '{pipeline}/{planner_id}'",
                f"parameters.{key}",
            )
    # Сначала проверяем явно запрошенные значения.
    explicit_values: dict[str, Any] = {}
    for key, value in requested_norm.items():
        spec_dict = parameters[key]
        spec = _spec_from_dict(spec_dict)
        if not spec.supported:
            raise ExperimentError(
                "UNSUPPORTED_PARAMETER",
                f"Параметр '{key}' не подтверждён для '{pipeline}/{planner_id}': {spec.support_reason}",
                f"parameters.{key}",
            )
        checked = _check_value(spec, value, f"parameters.{key}")
        explicit_values[key] = checked
    # Разрешаем зависимости и конфликтующие показатели.
    for spec_name, spec_dict in parameters.items():
        if spec_name in ("velocity_scaling", "acceleration_scaling", "planning_budget_s", "timeout_s"):
            if spec_name in explicit_values and spec_name in ("velocity_scaling", "acceleration_scaling"):
                if float(explicit_values[spec_name]) <= 0.0:
                    raise ExperimentError(
                        "PARAMETER_OUT_OF_RANGE",
                        f"Параметр '{spec_name}' должен быть в диапазоне (0; 1]",
                        f"parameters.{spec_name}",
                    )
    if "planning_budget_s" in explicit_values and "timeout_s" in explicit_values:
        if float(explicit_values["planning_budget_s"]) > float(explicit_values["timeout_s"]) + 1e-12:
            raise ExperimentError(
                "CONFLICTING_PARAMETERS",
                "Бюджет планирования planning_budget_s не может превышать внешний timeout_s",
                "parameters.planning_budget_s",
            )
    if "planning_time_limit" in explicit_values and "planning_budget_s" in explicit_values:
        if float(explicit_values["planning_time_limit"]) > float(explicit_values["planning_budget_s"]) + 1e-12:
            raise ExperimentError(
                "CONFLICTING_PARAMETERS",
                "Внутренний лимит planning_time_limit превышает бюджет planning_budget_s",
                "parameters.planning_time_limit",
            )
    if "num_rollouts" in explicit_values and "max_rollouts" in explicit_values:
        if int(explicit_values["num_rollouts"]) > int(explicit_values["max_rollouts"]):
            raise ExperimentError(
                "CONFLICTING_PARAMETERS",
                "Число num_rollouts не может превышать max_rollouts",
                "parameters.num_rollouts",
            )
    effective: dict[str, Any] = {}
    for name, spec_dict in parameters.items():
        spec = _spec_from_dict(spec_dict)
        present = name in requested_norm
        if present:
            value = explicit_values[name]
            source = "request"
        elif spec.profile_value is not None:
            value = spec.profile_value
            source = "profile"
            # Значение профиля проверяем только для поддерживаемых полей.
            if spec.supported and value is not MISSING:
                try:
                    value = _check_value(spec, value, f"parameters.{name}")
                except ExperimentError:
                    if strict:
                        raise
                    value = None
        else:
            value = None
            source = "absent"
        effective[name] = value
        result[name] = {
            "requested_present": bool(present),
            "requested": requested_raw.get(name, MISSING) if requested_raw.get(name, MISSING) is not MISSING else None,
            "source": source,
            "effective": value,
            "scope": spec.scope,
            "supported": bool(spec.supported),
            "support_reason": spec.support_reason,
            "unit": spec.unit,
            "type": spec.value_type,
            "auto_semantics": spec.auto_semantics,
            "verification": spec.verification,
            "receipt": {
                "requested": name in requested_norm,
                "passed": value is not None,
                "confirmed": False,
                "method": spec.verification,
                "reason": "подтверждение возможно только после инициализации плагина",
            },
        }
    # Проверяем зависимости по итоговым значениям.
    if "num_rollouts" in effective and "max_rollouts" in effective and effective["num_rollouts"] is not None and effective["max_rollouts"] is not None:
        if int(effective["num_rollouts"]) > int(effective["max_rollouts"]):
            raise ExperimentError(
                "CONFLICTING_PARAMETERS",
                "Число num_rollouts не может превышать max_rollouts",
                "parameters.num_rollouts",
            )
    if "planning_time_limit" in effective and "planning_budget_s" in effective and effective["planning_time_limit"] is not None and effective["planning_budget_s"] is not None:
        if float(effective["planning_time_limit"]) > float(effective["planning_budget_s"]) + 1e-12:
            raise ExperimentError(
                "CONFLICTING_PARAMETERS",
                "Внутренний лимит planning_time_limit превышает запрошенный planning_budget_s",
                "parameters.planning_time_limit",
            )
    return {
        "pipeline": info["pipeline"],
        "planner_id": info["planner_id"],
        "version": info["version"],
        "plugin": info["plugin"],
        "catalog_available": info["available"],
        "parameters": result,
        "effective": effective,
    }


def _spec_from_dict(payload: dict) -> ParameterSpec:
    """Восстанавливает ParameterSpec из сериализуемого каталога."""
    range_payload = payload.get("range") or {}
    return ParameterSpec(
        name=str(payload.get("name", "")),
        purpose=str(payload.get("purpose", "")),
        scope=str(payload.get("scope", "")),
        value_type=str(payload.get("type", "")),
        unit=str(payload.get("unit", "")),
        minimum=range_payload.get("min"),
        maximum=range_payload.get("max"),
        exclusive_minimum=bool(range_payload.get("exclusive_min", False)),
        enum=list(payload.get("enum") or []),
        dependencies=list(payload.get("dependencies") or []),
        profile_value=payload.get("profile_value"),
        auto_semantics=str(payload.get("auto_semantics", "")),
        editable=bool(payload.get("editable", True)),
        verification=str(payload.get("verification", "")),
        supported=bool(payload.get("supported", True)),
        support_reason=str(payload.get("support_reason", "")),
        required=bool(payload.get("required", False)),
    )


# Подтверждение фактических значений после инициализации плагина.
_PLUGIN_CONFIRMABLE_FIELDS = {
    "ompl": {
        "velocity_scaling", "acceleration_scaling", "planning_budget_s",
        "planning_time_s", "timeout_s", "planning_attempts", "range",
        "discretization_step_s", "path_tolerance_rad",
    },
    "chomp": {
        "velocity_scaling", "acceleration_scaling", "planning_budget_s",
        "planning_time_s", "timeout_s", "planning_attempts", "max_iterations",
        "max_iterations_after_collision_free", "smoothness_cost_weight",
        "obstacle_cost_weight", "learning_rate", "ridge_factor",
        "collision_threshold", "planning_time_limit",
        "trajectory_initialization_method",
    },
    "stomp": {
        "velocity_scaling", "acceleration_scaling", "planning_budget_s",
        "planning_time_s", "timeout_s", "planning_attempts", "num_timesteps",
        "num_iterations", "num_iterations_after_valid", "num_rollouts",
        "max_rollouts", "exponentiated_cost_sensitivity", "control_cost_weight",
        "delta_t",
    },
    "pilz_industrial_motion_planner": {
        "velocity_scaling", "acceleration_scaling", "planning_budget_s",
        "planning_time_s", "timeout_s", "planning_attempts",
    },
}

# В установленных плагинах MoveIt 2.12.4 подтверждённого управления зерном нет:
# начальная конфигурация start не является зерном случайного генератора.
SEED_CONTROL_PLUGINS: set[str] = set()


def is_factor_confirmable(pipeline: str, parameter: str, *, plugin: str = "") -> tuple[bool, str]:
    """Возвращает, подтверждается ли фактор фактическим значением плагина."""
    key = _normalize_pipeline(pipeline)
    if parameter == "seed":
        if plugin in SEED_CONTROL_PLUGINS:
            return True, "плагин подтверждает чтение и установку зерна"
        return False, "установленный плагин не подтверждает управление зерном"
    allowed = _PLUGIN_CONFIRMABLE_FIELDS.get(key)
    if allowed is None:
        return False, f"для конвейера '{pipeline}' проверка фактических значений не реализована"
    if parameter not in allowed:
        return False, f"параметр '{parameter}' не подтверждается установленным плагином"
    return True, "сверка фактического значения параметра плагина после инициализации"


def verify_parameters(
    resolved: dict,
    observed: Optional[dict] = None,
    *,
    strict: bool = False,
) -> dict:
    """Проверяет фактические значения после инициализации и отмечает расхождения.

    В строгом режиме запрос с заведомо неподтверждаемым фактором отклоняется
    до запуска. Выявленное во время запуска расхождение помечается и исключает
    попытку из подтверждённой выборки, сохраняя исходные значения.
    """
    pipeline = str(resolved.get("pipeline") or "")
    planner_id = str(resolved.get("planner_id") or "")
    plugin = str(resolved.get("plugin") or "")
    if isinstance(observed, dict) and isinstance(observed.get("parameters"), dict):
        observed_values = observed["parameters"]
    elif isinstance(observed, dict):
        observed_values = observed
    else:
        observed_values = None
    fields: dict[str, dict] = {}
    discrepancies: list[dict] = []
    unconfirmable: list[str] = []
    requested_names: list[str] = []
    for name, entry in (resolved.get("parameters") or {}).items():
        receipt = copy.deepcopy(entry.get("receipt") or {})
        requested_present = bool(entry.get("requested_present"))
        if requested_present:
            requested_names.append(name)
        confirmable, method = is_factor_confirmable(pipeline, name, plugin=plugin)
        confirmed = False
        reason = ""
        if not confirmable:
            reason = method
            if requested_present:
                unconfirmable.append(name)
        elif observed_values is None:
            reason = "фактическое значение ещё не подтверждено после инициализации плагина"
        elif name not in observed_values:
            reason = "плагин не сообщил фактическое значение параметра"
        else:
            observed_value = observed_values[name]
            effective = entry.get("effective")
            if _values_equal(effective, observed_value):
                confirmed = True
                reason = "фактическое значение совпадает с переданным"
            else:
                reason = (
                    f"расхождение: передано {effective!r}, плагин сообщил {observed_value!r}"
                )
                discrepancies.append(
                    {
                        "parameter": name,
                        "effective": copy.deepcopy(effective),
                        "observed": copy.deepcopy(observed_value),
                        "reason": reason,
                    }
                )
        receipt.update(
            {
                "requested": requested_present,
                "passed": entry.get("effective") is not None,
                "confirmed": bool(confirmed),
                "method": method,
                "reason": reason,
                "confirmable": bool(confirmable),
            }
        )
        fields[name] = {
            "parameter": name,
            "requested": copy.deepcopy(entry.get("requested")),
            "effective": copy.deepcopy(entry.get("effective")),
            "observed": (
                copy.deepcopy(observed_values.get(name))
                if observed_values is not None and name in observed_values
                else None
            ),
            "confirmed": bool(confirmed),
            "confirmable": bool(confirmable),
            "reason": reason,
            "receipt": receipt,
        }
    if strict and unconfirmable:
        raise ExperimentError(
            "UNCONFIRMABLE_FACTOR",
            "Факторы не могут быть подтверждены установленным плагином: "
            + ", ".join(sorted(unconfirmable)),
            f"parameters.{unconfirmable[0]}",
        )
    status = "confirmed"
    if discrepancies:
        status = "discrepancy"
    elif unconfirmable:
        status = "unconfirmable"
    elif observed_values is None and any(
        fields[name]["confirmed"] is False for name in requested_names
    ):
        status = "unconfirmed"
    return {
        "pipeline": pipeline,
        "planner_id": planner_id,
        "plugin": plugin,
        "status": status,
        "confirmed": status == "confirmed",
        "excluded_from_confirmed": bool(discrepancies) or status in ("discrepancy", "unconfirmable"),
        "fields": fields,
        "requested": requested_names,
        "discrepancies": discrepancies,
        "unconfirmable": sorted(unconfirmable),
    }


def _values_equal(first: Any, second: Any) -> bool:
    """Сравнивает значения параметров с допуском для чисел и без bool-подмены."""
    if isinstance(first, bool) or isinstance(second, bool):
        return bool(first) is bool(second)
    if isinstance(first, (int, float)) and isinstance(second, (int, float)):
        return math.isclose(float(first), float(second), rel_tol=1e-9, abs_tol=1e-12)
    return first == second


def resolve_seed(
    pipeline: str,
    planner_id: str,
    *,
    requested_seed: Optional[int] = None,
    confirmed_seed: Optional[int] = None,
    plugin_supports_seed: Optional[bool] = None,
    plugin: str = "",
    start_state: Any = None,
) -> dict:
    """Фиксирует запрошенное и подтверждённое зерно без подмены стартом.

    ``start`` — начальная конфигурация суставов, а не зерно генератора:
    она никогда не записывается в поле зерна. Для неподтверждающих плагинов
    фактическое зерно отсутствует с русской причиной.
    """
    _ = start_state
    supports = (
        bool(plugin_supports_seed)
        if plugin_supports_seed is not None
        else plugin in SEED_CONTROL_PLUGINS
    )
    requested = None
    if requested_seed is not None and not isinstance(requested_seed, bool):
        try:
            requested = int(requested_seed)
        except (TypeError, ValueError) as exc:
            raise ExperimentError("INVALID_SEED", "Зерно должно быть целым числом", "seed") from exc
    confirmed = None
    reason = ""
    if not supports:
        if requested is not None:
            reason = (
                f"планировщик '{pipeline}/{planner_id}' не подтверждает управление зерном; "
                "начальное состояние start не является зерном"
            )
        else:
            reason = "зерно не запрашивалось; планировщик не подтверждает управление зерном"
    elif confirmed_seed is not None and not isinstance(confirmed_seed, bool):
        try:
            candidate = int(confirmed_seed)
        except (TypeError, ValueError):
            candidate = None
        if candidate is not None and (requested is None or candidate == requested):
            confirmed = candidate
        elif candidate is not None:
            reason = f"подтверждённое зерно {candidate} не совпадает с запрошенным {requested}"
        else:
            reason = "плагин не сообщил подтверждённое зерно"
    else:
        reason = "фактическое зерно не подтверждено плагином"
    return {
        "seed": confirmed,
        "seed_requested": requested,
        "seed_confirmed": confirmed,
        "seed_supported": bool(supports),
        "seed_absence_reason": "" if confirmed is not None else reason,
        "start_is_seed": False,
        "verification": "чтение зерна из плагина" if confirmed is not None else "не подтверждено",
    }


def partition_confirmed_runs(runs: list[dict]) -> dict:
    """Исключает попытки с расхождением параметров из подтверждённой выборки."""
    confirmed_runs: list[str] = []
    excluded: list[dict] = []
    for index, run in enumerate(runs):
        run_id = str(run.get("run_id") or run.get("id") or index)
        verification = run.get("parameter_verification") or run.get("verification") or {}
        status = str(verification.get("status") or "").lower()
        reason = ""
        if bool(run.get("excluded_from_confirmed")) or bool(verification.get("excluded_from_confirmed")):
            reason = str(
                run.get("exclusion_reason")
                or verification.get("reason")
                or "попытка исключена из подтверждённой выборки"
            )
        elif status in ("discrepancy", "unconfirmable"):
            reason = str(verification.get("reason") or f"статус подтверждения: {status}")
        elif run.get("parameter_discrepancy"):
            reason = str(run.get("parameter_discrepancy"))
        if reason:
            excluded.append({"run_id": run_id, "reason": reason})
        else:
            confirmed_runs.append(run_id)
    return {
        "confirmed_run_ids": confirmed_runs,
        "excluded": excluded,
        "confirmed_count": len(confirmed_runs),
        "excluded_count": len(excluded),
        "rule": "выявленное расхождение или неподтверждаемость фактора исключает попытку",
    }


def parameter_registry(version_map: Optional[dict] = None) -> dict:
    """Строит реестр адаптеров по умолчанию для всех зарегистрированных пар."""
    registry: dict[str, dict] = {}
    versions = version_map or {}
    for pipeline in ("ompl", "chomp", "stomp", "pilz_industrial_motion_planner"):
        if pipeline == "ompl":
            planners = sorted(OMPL_PLANNERS)
        elif pipeline == "chomp":
            planners = ["CHOMP"]
        elif pipeline == "stomp":
            planners = ["STOMP"]
        else:
            planners = sorted(PILZ_PLANNERS)
        for planner in planners:
            key = f"{pipeline}/{planner}"
            registry[key] = {
                "pipeline": pipeline,
                "planner_id": planner,
                "versions": list(versions.get(pipeline, [])),
                "adapter": "parameter_catalog",
            }
    return registry


__all__ = [
    "ParameterSpec",
    "ParameterCatalog",
    "catalog",
    "resolve_parameters",
    "verify_parameters",
    "is_factor_confirmable",
    "resolve_seed",
    "partition_confirmed_runs",
    "parameter_registry",
    "SUPPORTED_PLUGIN_VERSIONS",
    "PIPELINE_PLUGINS",
    "OMPL_PLANNERS",
    "OMPL_RANGE_PLANNERS",
    "PILZ_PLANNERS",
]
