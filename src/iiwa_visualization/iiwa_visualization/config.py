"""Загрузка и проверка конфигурации интерактивной сцены iiwa_visualization."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any, List, Optional

import yaml


class VisualizationConfigError(RuntimeError):
    """Ошибка конфигурации визуализации с русской причиной."""

    def __init__(self, message: str):
        super().__init__(message)


@dataclass(frozen=True)
class ServerConfig:
    """Адрес и порт HTTP-сервера клиента визуализации."""

    host: str
    port: int


@dataclass(frozen=True)
class ApiConfig:
    """Адрес внутреннего API /api/v1 этапа 12 для проксирования."""

    host: str
    port: int


@dataclass(frozen=True)
class GzwebConfig:
    """Параметры моста чтения сцены через WebSocket gz-launch."""

    gz_launch_port: int
    gz_launch_root: str
    read_only: bool
    allowed_operations: List[str]
    allowed_topics: List[str]
    asset_roots: List[str]


@dataclass(frozen=True)
class UiConfig:
    """Параметры интерфейса и отсутствие команд движения манипулятора."""

    motion_commands: bool
    status_poll_ms: int
    trajectory_poll_ms: int
    camera_reconnect_ms: int


@dataclass(frozen=True)
class GzwebLibraryConfig:
    """Зафиксированные версии клиента Gzweb и плагина gz-launch."""

    name: str
    version: str
    gz_launch_version: str


@dataclass(frozen=True)
class VisualizationConfig:
    """Полная конфигурация iiwa_visualization."""

    server: ServerConfig
    api: ApiConfig
    gzweb: GzwebConfig
    ui: UiConfig
    gzweb_library: GzwebLibraryConfig
    source_path: str = ""


def _require_mapping(raw: Any, key: str) -> dict:
    """Возвращает обязательный словарь секции конфигурации."""
    if not isinstance(raw, dict):
        raise VisualizationConfigError(
            f"Секция '{key}' в настройках визуализации должна быть словарём"
        )
    return raw


def _as_str(value: Any, key: str, default: str = "") -> str:
    """Читает строковое значение с русской диагностикой."""
    if value is None:
        return default
    if not isinstance(value, str):
        raise VisualizationConfigError(
            f"Настройка '{key}' должна быть строкой, получено: {value!r}"
        )
    return value.strip()


def _as_bool(value: Any, key: str, default: bool) -> bool:
    """Читает логическое значение."""
    if value is None:
        return bool(default)
    if isinstance(value, bool):
        return value
    raise VisualizationConfigError(
        f"Настройка '{key}' должна быть логическим значением, получено: {value!r}"
    )


def _as_int(value: Any, key: str, default: Optional[int], *, minimum: int = 0, maximum: Optional[int] = None) -> int:
    """Читает целое значение в допустимом диапазоне."""
    if value is None:
        if default is None:
            raise VisualizationConfigError(f"Не задана настройка {key}")
        return default
    if isinstance(value, bool) or not isinstance(value, int):
        raise VisualizationConfigError(
            f"Настройка '{key}' должна быть целым числом, получено: {value!r}"
        )
    number = int(value)
    if number < minimum or (maximum is not None and number > maximum):
        upper = "∞" if maximum is None else str(maximum)
        raise VisualizationConfigError(
            f"Настройка '{key}' должна быть в диапазоне [{minimum}; {upper}], получено: {number}"
        )
    return number


def _as_str_list(value: Any, key: str) -> List[str]:
    """Читает список строк; пустой список допустим только если явно задан."""
    if not isinstance(value, list) or not all(isinstance(item, str) for item in value):
        raise VisualizationConfigError(
            f"Настройка '{key}' должна быть списком строк, получено: {value!r}"
        )
    result = [item.strip() for item in value if item.strip()]
    if not result:
        raise VisualizationConfigError(f"Список '{key}' не может быть пустым")
    return result


def load_visualization_config(path: str) -> VisualizationConfig:
    """Загружает раздел visualization и проверяет обязательные ограничения."""
    config_path = Path(path)
    if not config_path.is_file():
        raise VisualizationConfigError(
            f"Не найден файл настроек визуализации: {config_path}"
        )
    try:
        raw = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    except Exception as exc:
        raise VisualizationConfigError(
            f"Не удалось прочитать YAML настроек визуализации '{config_path}': {exc}"
        ) from exc
    settings = _require_mapping(raw, "настройки")
    root = _require_mapping(settings.get("visualization"), "visualization")

    server_raw = _require_mapping(root.get("server"), "server")
    web = _require_mapping(settings.get("web"), "web")
    gzweb_raw = _require_mapping(root.get("gzweb"), "gzweb")
    ui_raw = _require_mapping(root.get("ui"), "ui")
    lib_raw = _require_mapping(root.get("gzweb_library"), "gzweb_library")

    server = ServerConfig(
        host=_as_str(server_raw.get("host"), "server.host", "0.0.0.0") or "0.0.0.0",
        port=_as_int(server_raw.get("port"), "server.port", 8008, minimum=1, maximum=65535),
    )
    api = ApiConfig(
        host="127.0.0.1",
        port=_as_int(web.get("port"), "web.port", None, minimum=1, maximum=65535),
    )
    allowed_ops = _as_str_list(
        gzweb_raw.get("allowed_operations"), "gzweb.allowed_operations"
    )
    allowed_topics = _as_str_list(
        gzweb_raw.get("allowed_topics"), "gzweb.allowed_topics"
    )
    asset_roots = _as_str_list(
        gzweb_raw.get("asset_roots"), "gzweb.asset_roots"
    )
    read_only = _as_bool(gzweb_raw.get("read_only"), "gzweb.read_only", True)
    if not read_only:
        raise VisualizationConfigError(
            "Мост Gzweb обязан работать только на чтение: gzweb.read_only должен быть true"
        )
    forbidden = {"pub_in", "pub", "req", "adv", "auth"} & set(allowed_ops)
    if forbidden:
        raise VisualizationConfigError(
            "В gzweb.allowed_operations запрещены управляющие операции: "
            + ", ".join(sorted(forbidden))
        )
    for topic_pattern in allowed_topics:
        if "control" in topic_pattern or topic_pattern.endswith("/cmd_vel"):
            raise VisualizationConfigError(
                f"Топик '{topic_pattern}' не относится к чтению сцены"
            )
    gzweb = GzwebConfig(
        gz_launch_port=_as_int(
            gzweb_raw.get("gz_launch_port"), "gzweb.gz_launch_port", 0, minimum=0, maximum=65535
        ),
        gz_launch_root=_as_str(gzweb_raw.get("gz_launch_root"), "gzweb.gz_launch_root", ""),
        read_only=read_only,
        allowed_operations=allowed_ops,
        allowed_topics=allowed_topics,
        asset_roots=asset_roots,
    )

    motion_commands = _as_bool(ui_raw.get("motion_commands"), "ui.motion_commands", False)
    if motion_commands:
        raise VisualizationConfigError(
            "Команды движения манипулятора из интерфейса запрещены: ui.motion_commands должен быть false"
        )
    ui = UiConfig(
        motion_commands=False,
        status_poll_ms=_as_int(ui_raw.get("status_poll_ms"), "ui.status_poll_ms", 700, minimum=100, maximum=10000),
        trajectory_poll_ms=_as_int(ui_raw.get("trajectory_poll_ms"), "ui.trajectory_poll_ms", 2500, minimum=200, maximum=60000),
        camera_reconnect_ms=_as_int(ui_raw.get("camera_reconnect_ms"), "ui.camera_reconnect_ms", 800, minimum=100, maximum=10000),
    )
    library = GzwebLibraryConfig(
        name=_as_str(lib_raw.get("name"), "gzweb_library.name", "gzweb") or "gzweb",
        version=_as_str(lib_raw.get("version"), "gzweb_library.version", "") or "",
        gz_launch_version=_as_str(
            lib_raw.get("gz_launch_version"), "gzweb_library.gz_launch_version", ""
        )
        or "",
    )
    return VisualizationConfig(
        server=server,
        api=api,
        gzweb=gzweb,
        ui=ui,
        gzweb_library=library,
        source_path=str(config_path),
    )
