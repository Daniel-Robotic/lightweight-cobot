"""Общие вспомогательные функции управления экземпляром cobot CLI.

Модуль хранит пути настроек и визуализации, формирует временный файл
эффективных настроек без изменения пользовательского YAML и проверяет
принадлежащие экземпляру ресурсы.
"""

from __future__ import annotations

import os
import shutil
from pathlib import Path
from typing import Any, Dict, Optional

import yaml

from cobot import process

PROJECT_DIR = Path(__file__).parent.parent.parent
DEFAULT_CONFIG_PATH = PROJECT_DIR / "cobot-setting.yaml"


def settings_path(args: Optional[Any] = None) -> Path:
    """Возвращает путь к корневому файлу настроек.

    Приоритет: --settings команды, переменная COBOT_SETTINGS, затем
    cobot-setting.yaml в корне проекта.
    """
    explicit = getattr(args, "settings", None) if args is not None else None
    if explicit:
        return Path(str(explicit)).expanduser().resolve()
    env_value = os.environ.get("COBOT_SETTINGS", "").strip()
    if env_value:
        return Path(env_value).expanduser().resolve()
    return DEFAULT_CONFIG_PATH


def display_available() -> bool:
    """Возвращает True, если в окружении доступен графический дисплей."""
    return bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))


def visualization_port() -> int:
    """Возвращает порт локальной сцены Gzweb из visualization.yaml."""
    candidates = []
    try:
        from ament_index_python.packages import get_package_share_directory

        candidates.append(
            Path(get_package_share_directory("iiwa_config"))
            / "config"
            / "visualization.yaml"
        )
    except Exception:
        pass
    candidates.append(
        PROJECT_DIR / "src" / "iiwa_config" / "config" / "visualization.yaml"
    )
    for path in candidates:
        if not path.is_file():
            continue
        try:
            data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
            port = int((data.get("server") or {}).get("port", 8008))
            if 0 < port < 65536:
                return port
        except Exception:
            continue
    return 8008


def settings_to_yaml_text(settings: Any) -> str:
    """Сериализует эффективные настройки без служебного поля camera_entries."""
    data: Dict[str, Any] = settings.to_dict()
    digital_twin = data.get("digital_twin")
    if isinstance(digital_twin, dict):
        gazebo = digital_twin.get("gazebo")
        if isinstance(gazebo, dict):
            gazebo.pop("camera_entries", None)
    return yaml.safe_dump(data, allow_unicode=True, sort_keys=False)


def adapter_command() -> Optional[list[str]]:
    """Возвращает команду тестового адаптера из COBOT_LAUNCH_ADAPTER, если задан."""
    raw = os.environ.get("COBOT_LAUNCH_ADAPTER", "").strip()
    if not raw:
        return None
    if os.path.isfile(raw) and os.access(raw, os.X_OK):
        return [raw]
    parts = raw.split()
    if len(parts) == 1 and shutil.which(parts[0]):
        return [shutil.which(parts[0]) or parts[0]]
    return parts
