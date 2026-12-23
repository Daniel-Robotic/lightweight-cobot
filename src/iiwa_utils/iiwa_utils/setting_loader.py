"""Загрузка, проверка и сохранение настроек робота.

Все ошибки настройки выбрасываются как SettingsError с устойчивым машинным
кодом в поле code и русским описанием причины в тексте сообщения.
Поддерживаются вложенные профили по ссылкам и приоритет CLI выше корневого
файла и профиля.
"""

import copy
import math
import os
from dataclasses import dataclass, field, fields, is_dataclass
from typing import Any, Dict, List, Optional, Tuple

import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

from .camera_profile import CameraProfileError, load_camera_profile
from . import scene_geometry


class SettingsErrorCode:
    """Стабильные машинные коды ошибок настройки."""

    FILE_NOT_FOUND = "SETTINGS_FILE_NOT_FOUND"
    INVALID_YAML = "SETTINGS_INVALID_YAML"
    ROOT_NOT_MAPPING = "SETTINGS_ROOT_NOT_MAPPING"
    EMPTY_PATH = "SETTINGS_EMPTY_PATH"
    BAD_PKG_URI = "SETTINGS_BAD_PKG_URI"
    PACKAGE_NOT_FOUND = "SETTINGS_PACKAGE_NOT_FOUND"
    MISSING_KEY = "SETTINGS_MISSING_KEY"
    INVALID_VALUE = "SETTINGS_INVALID_VALUE"
    FILE_MISSING = "SETTINGS_FILE_MISSING"
    PATH_NOT_FILE = "SETTINGS_PATH_NOT_FILE"
    DUPLICATE_KEY = "SETTINGS_DUPLICATE_KEY"
    PROFILE_CYCLE = "SETTINGS_PROFILE_CYCLE"
    INVALID_MODE = "SETTINGS_INVALID_MODE"
    INVALID_PORT = "SETTINGS_INVALID_PORT"
    INVALID_INTERVAL = "SETTINGS_INVALID_INTERVAL"
    INVALID_SCENE_OBJECT = "SETTINGS_INVALID_SCENE_OBJECT"
    DUPLICATE_SCENE_ID = "SETTINGS_DUPLICATE_SCENE_ID"


class SettingsError(RuntimeError):
    """Ошибка настройки: устойчивый машинный код и причина на русском."""

    def __init__(self, code: str, message: str):
        self.code = code
        super().__init__(message)


@dataclass(frozen=True)
class RobotCfg:
    """Параметры физического робота и его описания."""

    name: str
    ip: str
    port: int
    description: str
    fri_cycle_ms: int
    joint_position_tau: float
    active_controller: str  # Режим: "jtc" | "forward"
    joint_velocity_tau: float = 0.01


@dataclass(frozen=True)
class RuntimeCfg:
    """Режим запуска, среда исполнения и способ отображения."""

    mode: str     # Режим оборудования: "simulation" | "real"
    backend: str  # Среда запуска: "local" | "docker"
    viewer: str
    rviz: bool = False


@dataclass(frozen=True)
class PoseCfg:
    """Поза робота в сцене цифрового двойника."""

    position: str
    orientation: str


@dataclass(frozen=True)
class CameraOptionCfg:
    """Активная запись камеры из digital_twin.gazebo.cameras."""

    path: str
    points_enabled: Optional[bool] = None


@dataclass(frozen=True)
class GazeboCfg:
    """Параметры мира, позы и камер цифрового двойника Gazebo."""

    world: str
    pose: PoseCfg
    cameras: List[str]
    camera_entries: List[CameraOptionCfg] = field(default_factory=list)


@dataclass(frozen=True)
class RvizCfg:
    """Параметры визуализации RViz."""

    config: str


@dataclass(frozen=True)
class DigitalTwinCfg:
    """Настройки цифрового двойника."""

    gazebo: GazeboCfg
    rviz: RvizCfg


@dataclass(frozen=True)
class MoveitCfg:
    """Пути к статическим конфигурациям MoveIt."""

    srdf: str
    kinematics: str
    joint_limits: str
    pilz_limits: str
    initial_positions: str
    moveit_controllers: str
    moveit_cpp: str
    controlled_stop: str
    benchmark: str


@dataclass(frozen=True)
class ControllerCfg:
    """Настройки контроллера и конфигурации MoveIt."""

    controller_path: str
    moveit: MoveitCfg


@dataclass(frozen=True)
class PlanningCfg:
    """Параметры планирования движения."""

    pose_link: str
    planning_group: str
    default_frame: str
    default_planner: str
    planning_attempts: int


@dataclass(frozen=True)
class ToolCfg:
    """Выбранный активный инструмент."""

    active: str   # ключ из tools.yaml: "none" | "patron" | ...


@dataclass(frozen=True)
class WebCfg:
    """Параметры веб-интерфейса."""

    enabled: bool
    host: str
    port: int
    joint_limits: str  # разрешённый абсолютный путь к joint_limits.yaml


@dataclass(frozen=True)
class FoxgloveCfg:
    """Параметры моста foxglove_bridge."""

    enabled: bool                       # Запускать ли foxglove_bridge
    port: int                           # WebSocket-порт (обычно 8765)
    address: str                        # Адрес прослушивания (0.0.0.0 = все интерфейсы)
    debug: bool                         # Подробное логирование моста
    tls: bool                           # Включить TLS-шифрование
    certfile: str                       # Путь к SSL-сертификату (при tls=true)
    keyfile: str                        # Путь к приватному ключу SSL (при tls=true)
    topic_whitelist: List[str]          # Regex топиков, публикуемых клиенту
    param_whitelist: List[str]          # Regex ROS-параметров, видимых клиенту
    service_whitelist: List[str]        # Regex сервисов, доступных клиенту
    client_topic_whitelist: List[str]   # Regex топиков, в которые клиент может писать
    min_qos_depth: int                  # Минимальная глубина QoS-очереди
    max_qos_depth: int                  # Максимальная глубина QoS-очереди
    num_threads: int                    # Потоки моста (0 = авто по CPU)
    send_buffer_limit: int              # Лимит буфера отправки в байтах
    use_sim_time: bool                  # Использовать /clock вместо системного времени
    capabilities: List[str]             # Возможности, открытые клиенту
    include_hidden: bool                # Показывать скрытые топики/сервисы
    asset_uri_allowlist: List[str]      # Разрешённые package://-URI для отдачи ассетов
    ignore_unresponsive_param_nodes: bool  # Не падать при зависших param-нодах


@dataclass(frozen=True)
class ScenePoseCfg:
    """Поза объекта сцены в метрах и углах KUKA ABC (ZYX) в радианах."""

    x: float
    y: float
    z: float
    a: float = 0.0
    b: float = 0.0
    c: float = 0.0


@dataclass(frozen=True)
class SceneObjectCfg:
    """Описание начального объекта сцены из настроек."""

    id: str
    shape: str
    dimensions: Tuple[float, float, float]
    pose: ScenePoseCfg
    frame_id: str = "base_link"
    stamp: Tuple[int, int] = (0, 0)
    is_static: bool = True
    collision_enabled: bool = True


@dataclass(frozen=True)
class SceneCfg:
    """Начальные объекты сцены, загружаемые до готовности планирования."""

    objects: Tuple[SceneObjectCfg, ...] = ()


@dataclass(frozen=True)
class Settings:
    """Корневые настройки запуска робота."""

    robot: RobotCfg
    runtime: RuntimeCfg
    digital_twin: DigitalTwinCfg
    planning: PlanningCfg
    controller: ControllerCfg
    tool: ToolCfg
    web: WebCfg
    foxglove: FoxgloveCfg
    scene: SceneCfg = field(default_factory=SceneCfg)

    def to_dict(self) -> Dict[str, Any]:
        """Преобразует настройки во вложенный словарь."""
        def _convert(obj: Any) -> Any:
            if is_dataclass(obj):
                return {f.name: _convert(getattr(obj, f.name)) for f in fields(obj)}
            if isinstance(obj, dict):
                return {k: _convert(v) for k, v in obj.items()}
            if isinstance(obj, (list, tuple)):
                return [_convert(x) for x in obj]
            return obj

        return _convert(self)

    def to_yaml(self) -> str:
        """Сериализует настройки в YAML с сохранением кириллицы."""
        return yaml.safe_dump(self.to_dict(), sort_keys=False, allow_unicode=True)

class _DuplicateKeyError(Exception):
    """Внутренняя ошибка поиска повторяющегося ключа YAML."""

    def __init__(self, key: str, line: int):
        self.key = key
        self.line = line
        super().__init__(f"Повторяющийся ключ {key} в строке {line}")


class _UniqueKeyLoader(yaml.SafeLoader):
    """Загрузчик YAML, отклоняющий повторяющиеся ключи словарей."""

    def construct_mapping(self, node: Any, deep: bool = False) -> Dict[Any, Any]:
        """Создаёт словарь и проверяет уникальность всех ключей."""
        if not isinstance(node, yaml.MappingNode):
            raise yaml.constructor.ConstructorError(
                None,
                None,
                f"Ожидался словарь, получен узел {node.id}",
                node.start_mark,
            )
        self.flatten_mapping(node)
        mapping: Dict[Any, Any] = {}
        for key_node, value_node in node.value:
            key = self.construct_object(key_node, deep=deep)
            try:
                hash(key)
            except TypeError as exc:
                raise yaml.constructor.ConstructorError(
                    "при чтении словаря",
                    None,
                    f"Ключ словаря должен быть хешируемым: {key!r}",
                    key_node.start_mark,
                ) from exc
            if key in mapping:
                raise _DuplicateKeyError(
                    str(key),
                    key_node.start_mark.line + 1,
                )
            mapping[key] = self.construct_object(value_node, deep=deep)
        return mapping


# Вспомогательные функции загрузки и проверки значений
def load_yaml(path: str) -> Dict[str, Any]:
    """Загружает YAML-файл и требует, чтобы его корнем был словарь."""
    path = os.path.abspath(path)
    if not os.path.exists(path):
        raise SettingsError(
            SettingsErrorCode.FILE_NOT_FOUND,
            f"Файл настроек не найден: {path}",
        )
    try:
        with open(path, "r", encoding="utf-8") as f:
            data = yaml.load(f, Loader=_UniqueKeyLoader)
    except _DuplicateKeyError as exc:
        raise SettingsError(
            SettingsErrorCode.DUPLICATE_KEY,
            f"Повторяющийся ключ '{exc.key}' в файле настроек {path} "
            f"(строка {exc.line})",
        ) from exc
    except yaml.YAMLError as exc:
        raise SettingsError(
            SettingsErrorCode.INVALID_YAML,
            f"Некорректный YAML в файле настроек {path}: {exc}",
        ) from exc
    if data is None:
        data = {}
    if not isinstance(data, dict):
        raise SettingsError(
            SettingsErrorCode.ROOT_NOT_MAPPING,
            f"Корень файла настроек должен быть словарём: {path}",
        )
    return data


def resolve_path(value: str, settings_dir: str, key: Optional[str] = None) -> str:
    """Разрешает путь настройки, включая ссылки вида pkg://<пакет>/<путь>."""
    key_suffix = f" для настройки '{key}'" if key else ""
    if not isinstance(value, str) or not value.strip():
        if key:
            message = f"Пустое значение пути в настройке '{key}'"
        else:
            message = "Пустое значение пути в настройках"
        raise SettingsError(SettingsErrorCode.EMPTY_PATH, message)
    value = value.strip()
    if value.startswith("pkg://"):
        rest = value[len("pkg://"):]
        if "/" not in rest:
            raise SettingsError(
                SettingsErrorCode.BAD_PKG_URI,
                f"Некорректный путь pkg://{key_suffix}: {value} "
                "(требуется pkg://<пакет>/<путь>)",
            )
        pkg, rel = rest.split("/", 1)
        if not pkg or not rel or pkg.startswith("/") or rel.startswith("/"):
            raise SettingsError(
                SettingsErrorCode.BAD_PKG_URI,
                f"Некорректный путь pkg://{key_suffix}: {value} "
                "(требуется pkg://<пакет>/<путь>)",
            )
        try:
            share = get_package_share_directory(pkg)
        except PackageNotFoundError as exc:
            raise SettingsError(
                SettingsErrorCode.PACKAGE_NOT_FOUND,
                f"Пакет '{pkg}' из пути {value}{key_suffix} не найден",
            ) from exc
        return os.path.normpath(os.path.join(share, rel))
    if os.path.isabs(value):
        return os.path.normpath(value)
    return os.path.normpath(os.path.join(settings_dir, value))


def require(d: Dict[str, Any], key: str, full_key: Optional[str] = None) -> Any:
    """Возвращает обязательный ключ словаря или сообщает об ошибке настройки."""
    if key not in d:
        name = full_key or key
        raise SettingsError(
            SettingsErrorCode.MISSING_KEY,
            f"В настройках отсутствует обязательный ключ '{name}'",
        )
    return d[key]


def _as_mapping(value: Any, key: str) -> Dict[str, Any]:
    """Проверяет, что значение настройки является словарём."""
    if not isinstance(value, dict):
        raise SettingsError(
            SettingsErrorCode.INVALID_VALUE,
            f"Настройка '{key}' должна быть словарём: {value!r}",
        )
    return value


def _require_mapping(parent: Dict[str, Any], key: str) -> Dict[str, Any]:
    """Возвращает обязательную секцию настроек как словарь."""
    return _as_mapping(require(parent, key), key)


def _optional_mapping(parent: Dict[str, Any], key: str) -> Dict[str, Any]:
    """Возвращает необязательную секцию настроек как словарь."""
    value = parent.get(key)
    if value is None:
        return {}
    return _as_mapping(value, key)


def _as_str(value: Any, key: str) -> str:
    """Проверяет строковое значение настройки."""
    if value is None or isinstance(value, (dict, list)):
        raise SettingsError(
            SettingsErrorCode.INVALID_VALUE,
            f"Настройка '{key}' должна быть строкой: {value!r}",
        )
    return str(value)


def _as_int(value: Any, key: str) -> int:
    """Проверяет целое значение настройки."""
    if isinstance(value, bool):
        raise SettingsError(
            SettingsErrorCode.INVALID_VALUE,
            f"Настройка '{key}' должна быть целым числом: {value!r}",
        )
    try:
        return int(value)
    except (TypeError, ValueError) as exc:
        raise SettingsError(
            SettingsErrorCode.INVALID_VALUE,
            f"Настройка '{key}' должна быть целым числом: {value!r}",
        ) from exc


def _as_float(value: Any, key: str) -> float:
    """Проверяет вещественное значение настройки."""
    if isinstance(value, bool):
        raise SettingsError(
            SettingsErrorCode.INVALID_VALUE,
            f"Настройка '{key}' должна быть числом: {value!r}",
        )
    try:
        return float(value)
    except (TypeError, ValueError) as exc:
        raise SettingsError(
            SettingsErrorCode.INVALID_VALUE,
            f"Настройка '{key}' должна быть числом: {value!r}",
        ) from exc


def _as_bool(value: Any, key: str) -> bool:
    """Проверяет логическое значение настройки."""
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return bool(value)
    if isinstance(value, str):
        normalized = value.strip().lower()
        if normalized in ("true", "1", "yes", "да"):
            return True
        if normalized in ("false", "0", "no", "нет"):
            return False
    raise SettingsError(
        SettingsErrorCode.INVALID_VALUE,
        f"Настройка '{key}' должна быть логическим значением: {value!r}",
    )


def _as_list(value: Any, key: str) -> list:
    """Проверяет, что значение настройки является списком."""
    if not isinstance(value, list):
        raise SettingsError(
            SettingsErrorCode.INVALID_VALUE,
            f"Настройка '{key}' должна быть списком",
        )
    return list(value)


def _validate_mode(value: Any, key: str, allowed: Tuple[str, ...]) -> str:
    """Проверяет значение перечисления runtime и отклоняет неизвестный режим."""
    text = _as_str(value, key)
    if text not in allowed:
        raise SettingsError(
            SettingsErrorCode.INVALID_MODE,
            f"Недопустимое значение настройки '{key}': {text!r} "
            f"(допустимо: {', '.join(allowed)})",
        )
    return text


def _validate_port(value: int, key: str) -> int:
    """Проверяет номер порта в диапазоне 1..65535."""
    if value < 1 or value > 65535:
        raise SettingsError(
            SettingsErrorCode.INVALID_PORT,
            f"Недопустимый порт в настройке '{key}': {value} (допустимо 1..65535)",
        )
    return value


def _validate_positive_int(value: int, key: str) -> int:
    """Проверяет положительный целочисленный интервал."""
    if value <= 0:
        raise SettingsError(
            SettingsErrorCode.INVALID_INTERVAL,
            f"Недопустимый интервал в настройке '{key}': {value} "
            "(требуется положительное целое число)",
        )
    return value


def _validate_nonnegative_int(value: int, key: str) -> int:
    """Проверяет неотрицательное целое значение интервала."""
    if value < 0:
        raise SettingsError(
            SettingsErrorCode.INVALID_INTERVAL,
            f"Недопустимый интервал в настройке '{key}': {value} "
            "(требуется неотрицательное целое число)",
        )
    return value


def _validate_positive_float(value: float, key: str) -> float:
    """Проверяет положительное конечное значение интервала."""
    if not math.isfinite(value) or value <= 0:
        raise SettingsError(
            SettingsErrorCode.INVALID_INTERVAL,
            f"Недопустимый интервал в настройке '{key}': {value} "
            "(требуется положительное число)",
        )
    return value


def assert_file(path: str, key: str) -> None:
    """Проверяет существование файла, на который ссылается настройка."""
    if not os.path.exists(path):
        raise SettingsError(
            SettingsErrorCode.FILE_MISSING,
            f"Файл для настройки '{key}' не найден: {path}",
        )
    if not os.path.isfile(path):
        raise SettingsError(
            SettingsErrorCode.PATH_NOT_FILE,
            f"Путь для настройки '{key}' не является файлом: {path}",
        )


# Ключи, которыми подключаются вложенные профили настроек.
_PROFILE_KEYS = (
    "profile",
    "profiles",
    "include",
    "includes",
    "extends",
    "base",
    "defaults",
)


def _deep_copy_value(value: Any) -> Any:
    """Возвращает глубокую копию значения настройки."""
    return copy.deepcopy(value)


def _deep_merge(base: Any, override: Any) -> Any:
    """Объединяет словари рекурсивно, а списки и скаляры заменяет целиком."""
    if isinstance(base, dict) and isinstance(override, dict):
        result = {key: _deep_copy_value(value) for key, value in base.items()}
        for key, value in override.items():
            if key in result and isinstance(result[key], dict) and isinstance(value, dict):
                result[key] = _deep_merge(result[key], value)
            else:
                result[key] = _deep_copy_value(value)
        return result
    return _deep_copy_value(override)


def _expand_nested_value(value: Any, current_path: str, stack: Tuple[str, ...]) -> Any:
    """Рекурсивно раскрывает вложенные профили в значении настройки."""
    if isinstance(value, dict):
        return _expand_profile_mapping(value, current_path, stack)
    if isinstance(value, list):
        expanded: List[Any] = []
        for item in value:
            if isinstance(item, (dict, list)):
                expanded.append(_expand_nested_value(item, current_path, stack))
            else:
                expanded.append(_deep_copy_value(item))
        return expanded
    return _deep_copy_value(value)


def _expand_profile_mapping(
    mapping: Dict[str, Any],
    current_path: str,
    stack: Tuple[str, ...],
) -> Dict[str, Any]:
    """Загружает профили по ссылкам и накладывает локальные ключи поверх них."""
    if not isinstance(mapping, dict):
        raise SettingsError(
            SettingsErrorCode.INVALID_VALUE,
            f"Профиль настроек должен быть словарём: {current_path}",
        )
    merged: Dict[str, Any] = {}
    local: Dict[str, Any] = {}
    current_dir = os.path.dirname(current_path)

    for key, value in mapping.items():
        if key in _PROFILE_KEYS and isinstance(value, (str, list)):
            references = [value] if isinstance(value, str) else value
            for index, reference in enumerate(references):
                reference_key = key if isinstance(value, str) else f"{key}[{index}]"
                reference_text = _as_str(reference, reference_key)
                reference_path = resolve_path(reference_text, current_dir, key=reference_key)
                profile_data = _load_profile_mapping(reference_path, stack)
                merged = _deep_merge(merged, profile_data)
            continue
        local[key] = _expand_nested_value(value, current_path, stack)

    return _deep_merge(merged, local)


def _load_profile_mapping(path: str, stack: Tuple[str, ...]) -> Dict[str, Any]:
    """Загружает файл профиля с защитой от циклических ссылок."""
    canonical = os.path.realpath(os.path.abspath(path))
    if canonical in stack:
        cycle = " -> ".join((*stack, canonical))
        raise SettingsError(
            SettingsErrorCode.PROFILE_CYCLE,
            f"Обнаружен цикл ссылок профилей настроек: {cycle}",
        )
    raw = load_yaml(canonical)
    return _expand_profile_mapping(raw, canonical, (*stack, canonical))


def _normalize_overrides(overrides: Optional[Dict[str, Any]]) -> Dict[str, Any]:
    """Преобразует вложенные и точечные переопределения CLI в плоский словарь."""
    if overrides is None:
        return {}
    if not isinstance(overrides, dict):
        raise SettingsError(
            SettingsErrorCode.INVALID_VALUE,
            "Переопределения CLI должны быть словарём",
        )
    flat: Dict[str, Any] = {}

    def _walk(mapping: Dict[str, Any], prefix: str) -> None:
        for key, value in mapping.items():
            name = str(key)
            path = f"{prefix}.{name}" if prefix else name
            if isinstance(value, dict):
                _walk(value, path)
            else:
                # Короткие имена режимов CLI относятся к секции runtime.
                if not prefix and name in ("mode", "backend", "viewer"):
                    path = f"runtime.{name}"
                flat[path] = value

    _walk(overrides, "")
    return flat


def _apply_overrides(
    raw: Dict[str, Any],
    overrides: Optional[Dict[str, Any]],
) -> Dict[str, Any]:
    """Применяет временные переопределения CLI, не изменяя исходные файлы."""
    flat = _normalize_overrides(overrides)
    if not flat:
        return _deep_copy_value(raw)
    result = _deep_copy_value(raw)
    for path, value in flat.items():
        parts = path.split(".")
        current: Dict[str, Any] = result
        for part in parts[:-1]:
            next_value = current.get(part)
            if not isinstance(next_value, dict):
                next_value = {}
                current[part] = next_value
            current = next_value
        current[parts[-1]] = _deep_copy_value(value)
    return result


# Значения web по умолчанию
_WEB_DEFAULTS: Dict[str, Any] = {
    "enabled": False,
    "host": "0.0.0.0",
    "port": 8007,
    "joint_limits": "pkg://iiwa_config/config/moveit/joint_limits.yaml",
}

# Значения runtime по умолчанию
_RUNTIME_DEFAULTS: Dict[str, Any] = {
    "mode": "simulation",
    "backend": "local",
    "viewer": "headless",
    "rviz": False,
}

RUNTIME_MODES = ("simulation", "real")
RUNTIME_BACKENDS = ("local", "docker")
RUNTIME_VIEWERS = ("gui", "headless")

# Значения pose по умолчанию
_POSE_DEFAULTS: Dict[str, str] = {
    "position": "0 0 0",
    "orientation": "0 0 1 0",
}


def _parse_runtime(raw: Optional[Dict[str, Any]]) -> RuntimeCfg:
    """Разбирает секцию runtime и проверяет допустимые режимы."""
    section = _as_mapping(raw if raw is not None else {}, "runtime")

    def get(key: str) -> Any:
        return section.get(key, _RUNTIME_DEFAULTS[key])

    mode = _validate_mode(get("mode"), "runtime.mode", RUNTIME_MODES)
    backend = _validate_mode(get("backend"), "runtime.backend", RUNTIME_BACKENDS)
    viewer = _validate_mode(get("viewer"), "runtime.viewer", RUNTIME_VIEWERS)
    return RuntimeCfg(mode=mode, backend=backend, viewer=viewer, rviz=_as_bool(get("rviz"), "runtime.rviz"))


def _parse_pose(raw: Any, key: str) -> PoseCfg:
    """Разбирает позу робота в сцене из словаря или строки."""
    if raw is None:
        return PoseCfg(
            position=_POSE_DEFAULTS["position"],
            orientation=_POSE_DEFAULTS["orientation"],
        )
    if isinstance(raw, str):
        text = raw.strip()
        if not text:
            raise SettingsError(
                SettingsErrorCode.EMPTY_PATH,
                f"Пустое значение позы в настройке '{key}'",
            )
        parts = text.replace(",", " ").split()
        if len(parts) >= 6:
            return PoseCfg(
                position=" ".join(parts[:3]),
                orientation=" ".join(parts[3:]),
            )
        return PoseCfg(position=text, orientation=_POSE_DEFAULTS["orientation"])
    section = _as_mapping(raw, key)
    position = _as_str(
        section.get("position", section.get("xyz", _POSE_DEFAULTS["position"])),
        f"{key}.position",
    )
    orientation = _as_str(
        section.get(
            "orientation",
            section.get("rotation", section.get("rpy", _POSE_DEFAULTS["orientation"])),
        ),
        f"{key}.orientation",
    )
    return PoseCfg(position=position, orientation=orientation)


def _parse_cameras(
    raw: Any,
    settings_dir: str,
    key: str,
) -> Tuple[List[str], List[CameraOptionCfg]]:
    """Разбирает список камер, пропуская выключенные записи без файлов.

    Поддерживается обратная совместимость со строкой пути и словарём
    {path, enabled}; дополнительный ключ points_enabled (или publish_points)
    независимо управляет потоком облака точек.
    """
    values = _as_list(raw if raw is not None else [], key)
    cameras: List[str] = []
    entries: List[CameraOptionCfg] = []
    for index, item in enumerate(values):
        item_key = f"{key}[{index}]"
        points_enabled: Optional[bool] = None
        if isinstance(item, str):
            enabled = True
            raw_path: Any = item
            path_key = item_key
        elif isinstance(item, dict):
            enabled = _as_bool(item.get("enabled", True), f"{item_key}.enabled")
            if "points_enabled" in item:
                points_enabled = _as_bool(
                    item.get("points_enabled"), f"{item_key}.points_enabled"
                )
            elif "publish_points" in item:
                points_enabled = _as_bool(
                    item.get("publish_points"), f"{item_key}.publish_points"
                )
            if not enabled:
                continue
            raw_path = item.get("path", item.get("config", item.get("file")))
            if raw_path is None:
                raise SettingsError(
                    SettingsErrorCode.MISSING_KEY,
                    f"В настройках отсутствует обязательный ключ '{item_key}.path'",
                )
            path_key = f"{item_key}.path"
        else:
            raise SettingsError(
                SettingsErrorCode.INVALID_VALUE,
                f"Настройка '{item_key}' должна быть строкой или словарём: {item!r}",
            )
        if not enabled:
            continue
        resolved = resolve_path(_as_str(raw_path, path_key), settings_dir, key=path_key)
        cameras.append(resolved)
        entries.append(CameraOptionCfg(path=resolved, points_enabled=points_enabled))
    return cameras, entries


def _parse_web(raw: Optional[Dict[str, Any]], settings_dir: str) -> WebCfg:
    """Разбирает секцию web с подстановкой значений по умолчанию."""
    section = _as_mapping(raw if raw is not None else {}, "web")

    def get(key: str) -> Any:
        return section.get(key, _WEB_DEFAULTS[key])

    port = _validate_port(_as_int(get("port"), "web.port"), "web.port")
    return WebCfg(
        enabled=_as_bool(get("enabled"), "web.enabled"),
        host=_as_str(get("host"), "web.host"),
        port=port,
        joint_limits=resolve_path(
            _as_str(get("joint_limits"), "web.joint_limits"),
            settings_dir,
            key="web.joint_limits",
        ),
    )


# Значения foxglove по умолчанию
_FOXGLOVE_DEFAULTS: Dict[str, Any] = {
    "enabled": False,
    "port": 8765,
    "address": "0.0.0.0",
    "debug": False,
    "tls": False,
    "certfile": "",
    "keyfile": "",
    "topic_whitelist": [".*"],
    "param_whitelist": [".*"],
    "service_whitelist": [".*"],
    "client_topic_whitelist": [".*"],
    "min_qos_depth": 1,
    "max_qos_depth": 10,
    "num_threads": 0,
    "send_buffer_limit": 10_000_000,
    "use_sim_time": False,
    "capabilities": [
        "clientPublish",
        "parameters",
        "parametersSubscribe",
        "services",
        "connectionGraph",
        "assets",
    ],
    "include_hidden": False,
    "asset_uri_allowlist": [
        r"^package://(?:[-\w%]+/)*[-\w%.]+\.(?:dae|fbx|glb|gltf|jpeg|jpg|mtl|obj|png|stl|tif|tiff|urdf|webp|xacro)$"
    ],
    "ignore_unresponsive_param_nodes": True,
}


def _parse_foxglove(raw: Optional[Dict[str, Any]], settings_dir: str) -> FoxgloveCfg:
    """Разбирает секцию foxglove, подставляя значения по умолчанию."""
    section = _as_mapping(raw if raw is not None else {}, "foxglove")

    def get(key: str) -> Any:
        return section.get(key, _FOXGLOVE_DEFAULTS[key])

    def get_str_list(key: str) -> List[str]:
        values = _as_list(get(key), f"foxglove.{key}")
        return [_as_str(item, f"foxglove.{key}[]") for item in values]

    enabled = _as_bool(get("enabled"), "foxglove.enabled")
    tls = _as_bool(get("tls"), "foxglove.tls")
    port = _validate_port(_as_int(get("port"), "foxglove.port"), "foxglove.port")

    min_qos_depth = _validate_positive_int(
        _as_int(get("min_qos_depth"), "foxglove.min_qos_depth"),
        "foxglove.min_qos_depth",
    )
    max_qos_depth = _validate_positive_int(
        _as_int(get("max_qos_depth"), "foxglove.max_qos_depth"),
        "foxglove.max_qos_depth",
    )
    if max_qos_depth < min_qos_depth:
        raise SettingsError(
            SettingsErrorCode.INVALID_INTERVAL,
            f"Недопустимый интервал в настройке 'foxglove.max_qos_depth': "
            f"{max_qos_depth} меньше foxglove.min_qos_depth={min_qos_depth}",
        )
    num_threads = _validate_nonnegative_int(
        _as_int(get("num_threads"), "foxglove.num_threads"),
        "foxglove.num_threads",
    )
    send_buffer_limit = _validate_positive_int(
        _as_int(get("send_buffer_limit"), "foxglove.send_buffer_limit"),
        "foxglove.send_buffer_limit",
    )

    cert_raw = _as_str(get("certfile"), "foxglove.certfile")
    key_raw = _as_str(get("keyfile"), "foxglove.keyfile")
    if enabled and tls:
        if not cert_raw.strip():
            raise SettingsError(
                SettingsErrorCode.EMPTY_PATH,
                "Настройка 'foxglove.certfile' не может быть пустой при foxglove.enabled и foxglove.tls",
            )
        if not key_raw.strip():
            raise SettingsError(
                SettingsErrorCode.EMPTY_PATH,
                "Настройка 'foxglove.keyfile' не может быть пустой при foxglove.enabled и foxglove.tls",
            )
        certfile = resolve_path(cert_raw, settings_dir, key="foxglove.certfile")
        keyfile = resolve_path(key_raw, settings_dir, key="foxglove.keyfile")
    else:
        # Необязательные файлы выключенного TLS не разрешаются и не проверяются.
        certfile = cert_raw
        keyfile = key_raw

    return FoxgloveCfg(
        enabled=enabled,
        port=port,
        address=_as_str(get("address"), "foxglove.address"),
        debug=_as_bool(get("debug"), "foxglove.debug"),
        tls=tls,
        certfile=certfile,
        keyfile=keyfile,
        topic_whitelist=get_str_list("topic_whitelist"),
        param_whitelist=get_str_list("param_whitelist"),
        service_whitelist=get_str_list("service_whitelist"),
        client_topic_whitelist=get_str_list("client_topic_whitelist"),
        min_qos_depth=min_qos_depth,
        max_qos_depth=max_qos_depth,
        num_threads=num_threads,
        send_buffer_limit=send_buffer_limit,
        use_sim_time=_as_bool(get("use_sim_time"), "foxglove.use_sim_time"),
        capabilities=get_str_list("capabilities"),
        include_hidden=_as_bool(get("include_hidden"), "foxglove.include_hidden"),
        asset_uri_allowlist=get_str_list("asset_uri_allowlist"),
        ignore_unresponsive_param_nodes=_as_bool(
            get("ignore_unresponsive_param_nodes"),
            "foxglove.ignore_unresponsive_param_nodes",
        ),
    )


def _parse_scene(raw: Optional[Dict[str, Any]]) -> SceneCfg:
    """Разбирает необязательную секцию scene.objects и проверяет геометрию объектов."""
    if raw is None:
        return SceneCfg()
    section = _as_mapping(raw, "scene")
    if "objects" not in section or section.get("objects") is None:
        return SceneCfg()
    values = _as_list(section.get("objects"), "scene.objects")
    objects: List[SceneObjectCfg] = []
    seen: set[str] = set()
    for index, item in enumerate(values):
        key = f"scene.objects[{index}]"
        if not isinstance(item, dict):
            raise SettingsError(
                SettingsErrorCode.INVALID_SCENE_OBJECT,
                f"Объект сцены в настройке '{key}' должен быть словарём",
            )
        object_id = _as_str(item.get("id", ""), f"{key}.id").strip()
        if not object_id:
            raise SettingsError(
                SettingsErrorCode.INVALID_SCENE_OBJECT,
                f"Идентификатор объекта сцены в настройке '{key}.id' не может быть пустым",
            )
        if object_id in seen:
            raise SettingsError(
                SettingsErrorCode.DUPLICATE_SCENE_ID,
                f"Повторяющийся идентификатор объекта сцены '{object_id}' в настройке '{key}'",
            )
        seen.add(object_id)
        allowed_keys = {
            "id", "shape", "dimensions", "pose", "frame_id", "stamp",
            "is_static", "collision_enabled",
        }
        unknown = sorted(set(item.keys()) - allowed_keys)
        if unknown:
            raise SettingsError(
                SettingsErrorCode.INVALID_SCENE_OBJECT,
                f"Неизвестные поля объекта сцены '{object_id}' в настройке '{key}': {', '.join(unknown)}",
            )
        shape = _as_str(item.get("shape", ""), f"{key}.shape").strip().lower()
        if "dimensions" not in item:
            raise SettingsError(
                SettingsErrorCode.MISSING_KEY,
                f"В настройках отсутствует обязательный ключ '{key}.dimensions' для объекта '{object_id}'",
            )
        dims_value = item.get("dimensions")
        if isinstance(dims_value, dict):
            dims_raw = _as_mapping(dims_value, f"{key}.dimensions")
            if not {"x", "y", "z"} <= set(dims_raw.keys()):
                raise SettingsError(
                    SettingsErrorCode.MISSING_KEY,
                    f"Для объекта сцены '{object_id}' в '{key}.dimensions' требуются поля x, y, z",
                )
            dims_values = [
                _as_float(dims_raw.get("x"), f"{key}.dimensions.x"),
                _as_float(dims_raw.get("y"), f"{key}.dimensions.y"),
                _as_float(dims_raw.get("z"), f"{key}.dimensions.z"),
            ]
        elif isinstance(dims_value, (list, tuple)) and len(dims_value) == 3:
            # Эффективные настройки cobot run сохраняют кортеж размеров списком.
            dims_values = [
                _as_float(dims_value[0], f"{key}.dimensions[0]"),
                _as_float(dims_value[1], f"{key}.dimensions[1]"),
                _as_float(dims_value[2], f"{key}.dimensions[2]"),
            ]
        else:
            raise SettingsError(
                SettingsErrorCode.INVALID_VALUE,
                f"Настройка '{key}.dimensions' должна быть словарём с полями x, y, z "
                f"или списком из трёх чисел: {dims_value!r}",
            )
        try:
            dimensions = scene_geometry.normalize_dimensions(shape, dims_values)
        except ValueError as exc:
            raise SettingsError(
                SettingsErrorCode.INVALID_SCENE_OBJECT,
                f"Некорректная геометрия объекта сцены '{object_id}' в настройке '{key}': {exc}",
            ) from exc
        if "pose" not in item:
            raise SettingsError(
                SettingsErrorCode.MISSING_KEY,
                f"В настройках отсутствует обязательный ключ '{key}.pose' для объекта '{object_id}'",
            )
        pose_raw = _as_mapping(item.get("pose"), f"{key}.pose")
        if not {"x", "y", "z"} <= set(pose_raw.keys()):
            raise SettingsError(
                SettingsErrorCode.MISSING_KEY,
                f"Для объекта сцены '{object_id}' в '{key}.pose' требуются поля x, y, z",
            )
        allowed_pose = {"x", "y", "z", "a", "b", "c"}
        unknown_pose = sorted(set(pose_raw.keys()) - allowed_pose)
        if unknown_pose:
            raise SettingsError(
                SettingsErrorCode.INVALID_SCENE_OBJECT,
                f"Неизвестные поля позы объекта '{object_id}' в '{key}.pose': {', '.join(unknown_pose)}",
            )
        pose = ScenePoseCfg(
            x=_as_float(pose_raw.get("x"), f"{key}.pose.x"),
            y=_as_float(pose_raw.get("y"), f"{key}.pose.y"),
            z=_as_float(pose_raw.get("z"), f"{key}.pose.z"),
            a=_as_float(pose_raw.get("a", 0.0), f"{key}.pose.a"),
            b=_as_float(pose_raw.get("b", 0.0), f"{key}.pose.b"),
            c=_as_float(pose_raw.get("c", 0.0), f"{key}.pose.c"),
        )
        for pose_value, pose_name in (
            (pose.x, "x"), (pose.y, "y"), (pose.z, "z"),
            (pose.a, "a"), (pose.b, "b"), (pose.c, "c"),
        ):
            if not math.isfinite(pose_value):
                raise SettingsError(
                    SettingsErrorCode.INVALID_SCENE_OBJECT,
                    f"Некорректная поза объекта сцены '{object_id}' в настройке '{key}.pose.{pose_name}'",
                )
        frame_id = _as_str(item.get("frame_id", "base_link"), f"{key}.frame_id").strip() or "base_link"
        stamp = (0, 0)
        if "stamp" in item and item.get("stamp") is not None:
            stamp_raw = item.get("stamp")
            if isinstance(stamp_raw, dict):
                sec = _as_int(stamp_raw.get("sec", 0), f"{key}.stamp.sec")
                nanosec = _as_int(stamp_raw.get("nanosec", 0), f"{key}.stamp.nanosec")
            elif isinstance(stamp_raw, (list, tuple)) and len(stamp_raw) == 2:
                # Эффективные настройки сохраняют stamp как [sec, nanosec].
                sec = _as_int(stamp_raw[0], f"{key}.stamp[0]")
                nanosec = _as_int(stamp_raw[1], f"{key}.stamp[1]")
            else:
                seconds = _as_float(stamp_raw, f"{key}.stamp")
                if not math.isfinite(seconds) or seconds < 0.0:
                    raise SettingsError(
                        SettingsErrorCode.INVALID_SCENE_OBJECT,
                        f"Некорректная метка времени stamp объекта '{object_id}' в '{key}'",
                    )
                sec = int(math.floor(seconds))
                nanosec = int(round((seconds - sec) * 1e9))
            if sec < 0 or nanosec < 0 or nanosec >= 1_000_000_000:
                raise SettingsError(
                    SettingsErrorCode.INVALID_SCENE_OBJECT,
                    f"Некорректная метка времени stamp объекта '{object_id}' в '{key}'",
                )
            stamp = (sec, nanosec)
        is_static = _as_bool(item.get("is_static", True), f"{key}.is_static")
        collision_enabled = _as_bool(
            item.get("collision_enabled", True), f"{key}.collision_enabled"
        )
        objects.append(
            SceneObjectCfg(
                id=object_id,
                shape=shape,
                dimensions=(dimensions[0], dimensions[1], dimensions[2]),
                pose=pose,
                frame_id=frame_id,
                stamp=stamp,
                is_static=is_static,
                collision_enabled=collision_enabled,
            )
        )
    return SceneCfg(objects=tuple(objects))


def build_settings(
    settings_path: str,
    check_files: bool = True,
    overrides: Optional[Dict[str, Any]] = None,
) -> Settings:
    """Загружает настройки из YAML и при необходимости проверяет файлы ресурсов."""
    settings_path = os.path.abspath(settings_path)
    settings_dir = os.path.dirname(settings_path)

    raw = _load_profile_mapping(settings_path, ())
    import warnings
    if "visualization" in raw:
        warnings.warn("Секция visualization устарела и игнорируется.", stacklevel=2)
        raw.pop("visualization")
    runtime = raw.get("runtime")
    if isinstance(runtime, dict) and runtime.get("viewer") == "web":
        warnings.warn("Режим web устарел: запуск без окон. Используйте cobot gazebo или cobot rviz.", stacklevel=2)
        runtime.update(viewer="headless", rviz=False)
    raw = _apply_overrides(raw, overrides)

    # Секция физического робота
    robot_raw = _require_mapping(raw, "robot")
    port = _validate_port(
        _as_int(require(robot_raw, "port", "robot.port"), "robot.port"),
        "robot.port",
    )
    robot = RobotCfg(
        name=_as_str(require(robot_raw, "name", "robot.name"), "robot.name"),
        ip=_as_str(require(robot_raw, "ip", "robot.ip"), "robot.ip"),
        port=port,
        description=resolve_path(
            _as_str(
                require(robot_raw, "description", "robot.description"),
                "robot.description",
            ),
            settings_dir,
            key="robot.description",
        ),
        fri_cycle_ms=_validate_positive_int(
            _as_int(robot_raw.get("fri_cycle_ms", 5), "robot.fri_cycle_ms"),
            "robot.fri_cycle_ms",
        ),
        joint_position_tau=_validate_positive_float(
            _as_float(
                robot_raw.get("joint_position_tau", 0.04),
                "robot.joint_position_tau",
            ),
            "robot.joint_position_tau",
        ),
        active_controller=_validate_mode(
            robot_raw.get("active_controller", "jtc"),
            "robot.active_controller",
            ("jtc", "forward"),
        ),
        joint_velocity_tau=_validate_positive_float(
            _as_float(
                robot_raw.get("joint_velocity_tau", 0.01),
                "robot.joint_velocity_tau",
            ),
            "robot.joint_velocity_tau",
        ),
    )

    # Секция режима запуска
    runtime = _parse_runtime(raw.get("runtime"))

    # Секция цифрового двойника
    dt_raw = _require_mapping(raw, "digital_twin")
    gazebo_raw = _require_mapping(dt_raw, "gazebo")
    world_key = "digital_twin.gazebo.world"
    cameras, camera_entries = _parse_cameras(
        gazebo_raw.get("cameras", []),
        settings_dir,
        "digital_twin.gazebo.cameras",
    )
    gazebo = GazeboCfg(
        world=resolve_path(
            _as_str(require(gazebo_raw, "world", world_key), world_key),
            settings_dir,
            key=world_key,
        ),
        pose=_parse_pose(gazebo_raw.get("pose"), "digital_twin.gazebo.pose"),
        cameras=cameras,
        camera_entries=camera_entries,
    )
    rviz_raw = _require_mapping(dt_raw, "rviz")
    rviz = RvizCfg(
        config=resolve_path(
            _as_str(
                require(rviz_raw, "config", "digital_twin.rviz.config"),
                "digital_twin.rviz.config",
            ),
            settings_dir,
            key="digital_twin.rviz.config",
        )
    )
    digital_twin = DigitalTwinCfg(gazebo=gazebo, rviz=rviz)

    # Секция контроллера и MoveIt
    ctrl_raw = _require_mapping(raw, "controller")
    moveit_raw = _require_mapping(ctrl_raw, "moveit")

    moveit = MoveitCfg(
        srdf=resolve_path(
            _as_str(
                require(moveit_raw, "srdf", "controller.moveit.srdf"),
                "controller.moveit.srdf",
            ),
            settings_dir,
            key="controller.moveit.srdf",
        ),
        kinematics=resolve_path(
            _as_str(
                require(moveit_raw, "kinematics", "controller.moveit.kinematics"),
                "controller.moveit.kinematics",
            ),
            settings_dir,
            key="controller.moveit.kinematics",
        ),
        joint_limits=resolve_path(
            _as_str(
                require(moveit_raw, "joint_limits", "controller.moveit.joint_limits"),
                "controller.moveit.joint_limits",
            ),
            settings_dir,
            key="controller.moveit.joint_limits",
        ),
        pilz_limits=resolve_path(
            _as_str(
                require(moveit_raw, "pilz_limits", "controller.moveit.pilz_limits"),
                "controller.moveit.pilz_limits",
            ),
            settings_dir,
            key="controller.moveit.pilz_limits",
        ),
        initial_positions=resolve_path(
            _as_str(
                require(
                    moveit_raw,
                    "initial_positions",
                    "controller.moveit.initial_positions",
                ),
                "controller.moveit.initial_positions",
            ),
            settings_dir,
            key="controller.moveit.initial_positions",
        ),
        moveit_controllers=resolve_path(
            _as_str(
                require(
                    moveit_raw,
                    "moveit_controllers",
                    "controller.moveit.moveit_controllers",
                ),
                "controller.moveit.moveit_controllers",
            ),
            settings_dir,
            key="controller.moveit.moveit_controllers",
        ),
        moveit_cpp=resolve_path(
            _as_str(
                require(
                    moveit_raw,
                    "moveit_cpp",
                    "controller.moveit.moveit_cpp",
                ),
                "controller.moveit.moveit_cpp",
            ),
            settings_dir,
            key="controller.moveit.moveit_cpp",
        ),
        controlled_stop=resolve_path(
            _as_str(
                require(
                    moveit_raw,
                    "controlled_stop",
                    "controller.moveit.controlled_stop",
                ),
                "controller.moveit.controlled_stop",
            ),
            settings_dir,
            key="controller.moveit.controlled_stop",
        ),
        benchmark=resolve_path(
            _as_str(
                require(
                    moveit_raw,
                    "benchmark",
                    "controller.moveit.benchmark",
                ),
                "controller.moveit.benchmark",
            ),
            settings_dir,
            key="controller.moveit.benchmark",
        ),
    )
    controller = ControllerCfg(
        controller_path=resolve_path(
            _as_str(
                require(ctrl_raw, "controller_path", "controller.controller_path"),
                "controller.controller_path",
            ),
            settings_dir,
            key="controller.controller_path",
        ),
        moveit=moveit,
    )

    # Секция планирования
    planning_raw = _optional_mapping(raw, "planning")
    planning_attempts = _validate_positive_int(
        _as_int(
            planning_raw.get("planning_attempts", 3),
            "planning.planning_attempts",
        ),
        "planning.planning_attempts",
    )
    planning = PlanningCfg(
        pose_link=_as_str(planning_raw.get("pose_link", "link_ee"), "planning.pose_link"),
        planning_group=_as_str(
            planning_raw.get("planning_group", "iiwa_arm"),
            "planning.planning_group",
        ),
        default_frame=_as_str(
            planning_raw.get("default_frame", "base_link"),
            "planning.default_frame",
        ),
        default_planner=_as_str(
            planning_raw.get("default_planner", ""),
            "planning.default_planner",
        ),
        planning_attempts=planning_attempts,
    )

    # Секция инструмента
    tool_raw = _optional_mapping(raw, "tool")
    tool = ToolCfg(
        active=_as_str(tool_raw.get("active", "patron"), "tool.active"),
    )

    # Секции foxglove и web
    foxglove = _parse_foxglove(raw.get("foxglove"), settings_dir)
    web = _parse_web(raw.get("web"), settings_dir)
    scene = _parse_scene(raw.get("scene"))

    settings = Settings(
        robot=robot,
        runtime=runtime,
        digital_twin=digital_twin,
        planning=planning,
        controller=controller,
        tool=tool,
        web=web,
        foxglove=foxglove,
        scene=scene,
    )

    if check_files:
        for index, entry in enumerate(settings.digital_twin.gazebo.camera_entries):
            key = f"digital_twin.gazebo.cameras[{index}]"
            assert_file(entry.path, key)
            try:
                load_camera_profile(entry.path)
            except CameraProfileError as exc:
                raise SettingsError(
                    SettingsErrorCode.INVALID_VALUE,
                    f"Некорректный профиль камеры '{key}' ({entry.path}): {exc}",
                ) from exc

        assert_file(settings.robot.description, "robot.description")
        assert_file(settings.digital_twin.gazebo.world, "digital_twin.gazebo.world")
        assert_file(settings.digital_twin.rviz.config, "digital_twin.rviz.config")
        assert_file(settings.controller.controller_path, "controller.controller_path")
        assert_file(settings.controller.moveit.srdf, "controller.moveit.srdf")
        assert_file(settings.controller.moveit.kinematics, "controller.moveit.kinematics")
        assert_file(settings.controller.moveit.joint_limits, "controller.moveit.joint_limits")
        assert_file(settings.controller.moveit.pilz_limits, "controller.moveit.pilz_limits")
        assert_file(
            settings.controller.moveit.initial_positions,
            "controller.moveit.initial_positions",
        )
        assert_file(
            settings.controller.moveit.moveit_controllers,
            "controller.moveit.moveit_controllers",
        )
        assert_file(settings.controller.moveit.moveit_cpp, "controller.moveit.moveit_cpp")
        assert_file(
            settings.controller.moveit.controlled_stop,
            "controller.moveit.controlled_stop",
        )
        assert_file(
            settings.controller.moveit.benchmark,
            "controller.moveit.benchmark",
        )
        if settings.web.enabled:
            assert_file(settings.web.joint_limits, "web.joint_limits")
        if settings.foxglove.enabled and settings.foxglove.tls:
            assert_file(settings.foxglove.certfile, "foxglove.certfile")
            assert_file(settings.foxglove.keyfile, "foxglove.keyfile")

    return settings
