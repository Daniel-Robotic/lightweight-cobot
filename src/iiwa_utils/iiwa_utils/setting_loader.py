"""Загрузка, проверка и сохранение настроек робота.

Все ошибки настройки выбрасываются как SettingsError с устойчивым машинным
кодом в поле code и русским описанием причины в тексте сообщения.
"""

import os
from dataclasses import dataclass, fields, is_dataclass
from typing import Any, Dict, List, Optional, Type, TypeVar

import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

T = TypeVar("T")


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


@dataclass(frozen=True)
class WebotsCfg:
    """Параметры мира и камер симулятора Webots."""

    world: str
    transform: str
    rotation: str
    controller_timer: str
    cameras: List[str]


@dataclass(frozen=True)
class RvizCfg:
    """Параметры визуализации RViz."""

    config: str


@dataclass(frozen=True)
class DigitalTwinCfg:
    """Настройки цифрового двойника."""

    webots: WebotsCfg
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
    endpoints: str    # разрешённый абсолютный путь к api_endpoints.yaml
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
class Settings:
    """Корневые настройки запуска робота."""

    robot: RobotCfg
    digital_twin: DigitalTwinCfg
    controller: ControllerCfg
    planning: PlanningCfg
    tool: ToolCfg
    foxglove: FoxgloveCfg
    web: WebCfg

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

    def save_yaml(self, path: str) -> None:
        """Записывает настройки в YAML-файл по указанному пути."""
        path = os.path.abspath(path)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "w", encoding="utf-8") as f:
            f.write(self.to_yaml())

    @classmethod
    def from_yaml(cls: Type[T], settings_path: str, check_files: bool = True) -> T:
        """Загружает настройки из YAML-файла."""
        return build_settings(settings_path=settings_path, check_files=check_files)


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
            data = yaml.safe_load(f)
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


def resolve_path(value: str, settings_dir: str) -> str:
    """Разрешает путь настройки, включая ссылки вида pkg://<пакет>/<путь>."""
    if not isinstance(value, str) or not value.strip():
        raise SettingsError(
            SettingsErrorCode.EMPTY_PATH,
            "Пустое значение пути в настройках",
        )
    value = value.strip()
    if value.startswith("pkg://"):
        rest = value[len("pkg://"):]
        if "/" not in rest:
            raise SettingsError(
                SettingsErrorCode.BAD_PKG_URI,
                f"Некорректный путь pkg://: {value} (требуется pkg://<пакет>/<путь>)",
            )
        pkg, rel = rest.split("/", 1)
        if not pkg or not rel:
            raise SettingsError(
                SettingsErrorCode.BAD_PKG_URI,
                f"Некорректный путь pkg://: {value} (требуется pkg://<пакет>/<путь>)",
            )
        try:
            share = get_package_share_directory(pkg)
        except PackageNotFoundError as exc:
            raise SettingsError(
                SettingsErrorCode.PACKAGE_NOT_FOUND,
                f"Пакет '{pkg}' из пути {value} не найден",
            ) from exc
        return os.path.normpath(os.path.join(share, rel))
    if os.path.isabs(value):
        return os.path.normpath(value)
    return os.path.normpath(os.path.join(settings_dir, value))


def require(d: Dict[str, Any], key: str) -> Any:
    """Возвращает обязательный ключ словаря или сообщает об ошибке настройки."""
    if key not in d:
        raise SettingsError(
            SettingsErrorCode.MISSING_KEY,
            f"В настройках отсутствует обязательный ключ '{key}'",
        )
    return d[key]


def _as_mapping(value: Any, key: str) -> Dict[str, Any]:
    """Проверяет, что значение настройки является словарём."""
    if not isinstance(value, dict):
        raise SettingsError(
            SettingsErrorCode.INVALID_VALUE,
            f"Настройка '{key}' должна быть словарём",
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


# Значения веб-интерфейса по умолчанию
_WEB_DEFAULTS: Dict[str, Any] = {
    "enabled": False,
    "host": "0.0.0.0",
    "port": 8007,
    "endpoints": "pkg://iiwa_config/config/api_endpoints.yaml",
    "joint_limits": "pkg://iiwa_config/config/moveit/joint_limits.yaml",
}


def _parse_web(raw: Optional[Dict[str, Any]], settings_dir: str) -> WebCfg:
    """Разбирает секцию web с подстановкой значений по умолчанию."""
    section = _as_mapping(raw if raw is not None else {}, "web")

    def get(key: str) -> Any:
        return section.get(key, _WEB_DEFAULTS[key])

    return WebCfg(
        enabled=_as_bool(get("enabled"), "web.enabled"),
        host=_as_str(get("host"), "web.host"),
        port=_as_int(get("port"), "web.port"),
        endpoints=resolve_path(_as_str(get("endpoints"), "web.endpoints"), settings_dir),
        joint_limits=resolve_path(_as_str(get("joint_limits"), "web.joint_limits"), settings_dir),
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


def _parse_foxglove(raw: Optional[Dict[str, Any]]) -> FoxgloveCfg:
    """Разбирает секцию foxglove, подставляя значения по умолчанию."""
    section = _as_mapping(raw if raw is not None else {}, "foxglove")

    def get(key: str) -> Any:
        return section.get(key, _FOXGLOVE_DEFAULTS[key])

    def get_str_list(key: str) -> List[str]:
        values = _as_list(get(key), f"foxglove.{key}")
        return [_as_str(item, f"foxglove.{key}[]") for item in values]

    return FoxgloveCfg(
        enabled=_as_bool(get("enabled"), "foxglove.enabled"),
        port=_as_int(get("port"), "foxglove.port"),
        address=_as_str(get("address"), "foxglove.address"),
        debug=_as_bool(get("debug"), "foxglove.debug"),
        tls=_as_bool(get("tls"), "foxglove.tls"),
        certfile=_as_str(get("certfile"), "foxglove.certfile"),
        keyfile=_as_str(get("keyfile"), "foxglove.keyfile"),
        topic_whitelist=get_str_list("topic_whitelist"),
        param_whitelist=get_str_list("param_whitelist"),
        service_whitelist=get_str_list("service_whitelist"),
        client_topic_whitelist=get_str_list("client_topic_whitelist"),
        min_qos_depth=_as_int(get("min_qos_depth"), "foxglove.min_qos_depth"),
        max_qos_depth=_as_int(get("max_qos_depth"), "foxglove.max_qos_depth"),
        num_threads=_as_int(get("num_threads"), "foxglove.num_threads"),
        send_buffer_limit=_as_int(get("send_buffer_limit"), "foxglove.send_buffer_limit"),
        use_sim_time=_as_bool(get("use_sim_time"), "foxglove.use_sim_time"),
        capabilities=get_str_list("capabilities"),
        include_hidden=_as_bool(get("include_hidden"), "foxglove.include_hidden"),
        asset_uri_allowlist=get_str_list("asset_uri_allowlist"),
        ignore_unresponsive_param_nodes=_as_bool(
            get("ignore_unresponsive_param_nodes"),
            "foxglove.ignore_unresponsive_param_nodes",
        ),
    )


def build_settings(settings_path: str, check_files: bool = True) -> Settings:
    """Загружает настройки из YAML и при необходимости проверяет файлы ресурсов."""
    settings_path = os.path.abspath(settings_path)
    settings_dir = os.path.dirname(settings_path)

    raw = load_yaml(settings_path)

    # Секция физического робота
    robot_raw = _require_mapping(raw, "robot")
    robot = RobotCfg(
        name=_as_str(require(robot_raw, "name"), "robot.name"),
        ip=_as_str(require(robot_raw, "ip"), "robot.ip"),
        port=_as_int(require(robot_raw, "port"), "robot.port"),
        description=resolve_path(
            _as_str(require(robot_raw, "description"), "robot.description"),
            settings_dir,
        ),
        fri_cycle_ms=_as_int(robot_raw.get("fri_cycle_ms", 5), "robot.fri_cycle_ms"),
        joint_position_tau=_as_float(
            robot_raw.get("joint_position_tau", 0.04),
            "robot.joint_position_tau",
        ),
        active_controller=_as_str(
            robot_raw.get("active_controller", "jtc"),
            "robot.active_controller",
        ),
    )

    # Секция цифрового двойника
    dt_raw = _require_mapping(raw, "digital_twin")
    webots_raw = _require_mapping(dt_raw, "webots")
    cameras_raw = _as_list(
        webots_raw.get("cameras", []),
        "digital_twin.webots.cameras",
    )
    rviz_raw = _require_mapping(dt_raw, "rviz")

    cameras = [
        resolve_path(
            _as_str(camera, f"digital_twin.webots.cameras[{index}]"),
            settings_dir,
        )
        for index, camera in enumerate(cameras_raw)
    ]

    webots = WebotsCfg(
        world=resolve_path(
            _as_str(require(webots_raw, "world"), "digital_twin.webots.world"),
            settings_dir,
        ),
        transform=_as_str(
            require(webots_raw, "transform"),
            "digital_twin.webots.transform",
        ),
        rotation=_as_str(
            require(webots_raw, "rotation"),
            "digital_twin.webots.rotation",
        ),
        controller_timer=str(
            _as_int(
                require(webots_raw, "controller_timer"),
                "digital_twin.webots.controller_timer",
            )
        ),
        cameras=cameras,
    )
    rviz = RvizCfg(
        config=resolve_path(
            _as_str(require(rviz_raw, "config"), "digital_twin.rviz.config"),
            settings_dir,
        )
    )
    digital_twin = DigitalTwinCfg(webots=webots, rviz=rviz)

    # Секция контроллера и MoveIt
    ctrl_raw = _require_mapping(raw, "controller")
    moveit_raw = _require_mapping(ctrl_raw, "moveit")

    moveit = MoveitCfg(
        srdf=resolve_path(
            _as_str(require(moveit_raw, "srdf"), "controller.moveit.srdf"),
            settings_dir,
        ),
        kinematics=resolve_path(
            _as_str(require(moveit_raw, "kinematics"), "controller.moveit.kinematics"),
            settings_dir,
        ),
        joint_limits=resolve_path(
            _as_str(require(moveit_raw, "joint_limits"), "controller.moveit.joint_limits"),
            settings_dir,
        ),
        pilz_limits=resolve_path(
            _as_str(require(moveit_raw, "pilz_limits"), "controller.moveit.pilz_limits"),
            settings_dir,
        ),
        initial_positions=resolve_path(
            _as_str(
                require(moveit_raw, "initial_positions"),
                "controller.moveit.initial_positions",
            ),
            settings_dir,
        ),
        moveit_controllers=resolve_path(
            _as_str(
                require(moveit_raw, "moveit_controllers"),
                "controller.moveit.moveit_controllers",
            ),
            settings_dir,
        ),
        moveit_cpp=resolve_path(
            _as_str(require(moveit_raw, "moveit_cpp"), "controller.moveit.moveit_cpp"),
            settings_dir,
        ),
    )
    controller = ControllerCfg(
        controller_path=resolve_path(
            _as_str(require(ctrl_raw, "controller_path"), "controller.controller_path"),
            settings_dir,
        ),
        moveit=moveit,
    )

    # Секция планирования
    planning_raw = _optional_mapping(raw, "planning")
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
            planning_raw.get("default_planner", "ompl"),
            "planning.default_planner",
        ),
        planning_attempts=_as_int(
            planning_raw.get("planning_attempts", 3),
            "planning.planning_attempts",
        ),
    )

    # Секция инструмента
    tool_raw = _optional_mapping(raw, "tool")
    tool = ToolCfg(
        active=_as_str(tool_raw.get("active", "patron"), "tool.active"),
    )

    # Секции foxglove и web
    foxglove = _parse_foxglove(raw.get("foxglove"))
    web = _parse_web(raw.get("web"), settings_dir)

    settings = Settings(
        robot=robot,
        digital_twin=digital_twin,
        controller=controller,
        planning=planning,
        tool=tool,
        foxglove=foxglove,
        web=web,
    )

    if check_files:
        for i, cam_path in enumerate(settings.digital_twin.webots.cameras):
            assert_file(cam_path, f"digital_twin.webots.cameras[{i}]")

        assert_file(settings.robot.description, "robot.description")
        assert_file(settings.digital_twin.webots.world, "digital_twin.webots.world")
        assert_file(settings.digital_twin.rviz.config, "digital_twin.rviz.config")
        assert_file(settings.controller.controller_path, "controller.controller_path")
        assert_file(settings.controller.moveit.srdf, "controller.moveit.srdf")
        assert_file(settings.controller.moveit.kinematics, "controller.moveit.kinematics")
        assert_file(settings.controller.moveit.joint_limits, "controller.moveit.joint_limits")
        assert_file(settings.controller.moveit.pilz_limits, "controller.moveit.pilz_limits")
        assert_file(settings.controller.moveit.initial_positions, "controller.moveit.initial_positions")
        assert_file(settings.controller.moveit.moveit_controllers, "controller.moveit.moveit_controllers")
        assert_file(settings.controller.moveit.moveit_cpp, "controller.moveit.moveit_cpp")
        if settings.web.enabled:
            assert_file(settings.web.endpoints, "web.endpoints")
            assert_file(settings.web.joint_limits, "web.joint_limits")

    return settings
