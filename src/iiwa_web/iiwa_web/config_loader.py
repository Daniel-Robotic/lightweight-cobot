from __future__ import annotations

from pathlib import Path

import yaml


def resolve_package_path(package: str, relative: str) -> Path:
    """Ищет файл сначала через ament_index, затем по пути относительно src/."""
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory(package)) / relative
    except Exception:
        src = Path(__file__).parents[3]  # .../src/iiwa_web/iiwa_web/ -> .../src/
        return src / package / relative


def _parse_joint_limits_data(data: dict) -> tuple[list[str], list[tuple[float, float]]]:
    joints = data["joint_limits"]
    names: list[str] = []
    limits: list[tuple[float, float]] = []
    i = 1
    while f"joint{i}" in joints:
        j = joints[f"joint{i}"]
        names.append(f"joint{i}")
        limits.append((j["min_position"], j["max_position"]))
        i += 1
    return names, limits


def load_joint_names(
    path: str | None = None,
    package: str = "iiwa_config",
    relative: str = "config/moveit/joint_limits.yaml",
) -> list[str]:
    """Возвращает упорядоченный список имён суставов из joint_limits.yaml."""
    resolved = Path(path) if path else resolve_package_path(package, relative)
    with open(resolved) as f:
        data = yaml.safe_load(f)
    names, _ = _parse_joint_limits_data(data)
    return names


def load_joint_limits(
    path: str | None = None,
    package: str = "iiwa_config",
    relative: str = "config/moveit/joint_limits.yaml",
) -> list[tuple[float, float]]:
    """Возвращает список (min, max) для каждого сустава по порядку joint1..jointN."""
    resolved = Path(path) if path else resolve_package_path(package, relative)
    with open(resolved) as f:
        data = yaml.safe_load(f)
    _, limits = _parse_joint_limits_data(data)
    return limits


def load_joint_limits_full(path: str | None = None) -> dict:
    """Загружает полные пределы суставов из joint_limits.yaml (SI, радианы)."""
    resolved = Path(path) if path else resolve_package_path(
        "iiwa_config", "config/moveit/joint_limits.yaml"
    )
    with open(resolved, encoding="utf-8") as handle:
        data = yaml.safe_load(handle) or {}
    entries = data.get("joint_limits", {}) if isinstance(data, dict) else {}
    joints: dict[str, dict[str, float | bool]] = {}
    for index in range(1, 8):
        name = f"joint{index}"
        item = entries.get(name) if isinstance(entries, dict) else None
        if not isinstance(item, dict):
            continue
        joints[name] = {
            "min_position": float(item.get("min_position", -3.141592653589793)),
            "max_position": float(item.get("max_position", 3.141592653589793)),
            "max_velocity": float(item.get("max_velocity", 1.0)),
            "max_acceleration": float(item.get("max_acceleration", 1.0)),
            "max_jerk": float(item.get("max_jerk", 1.0)),
        }
    return {
        "units": {
            "position": "рад",
            "velocity": "рад/с",
            "acceleration": "рад/с^2",
            "jerk": "рад/с^3",
        },
        "joints": joints,
    }


def load_planning_profile(path: str | None = None) -> dict:
    """Загружает профиль планирования и кинематики."""
    resolved = Path(path) if path else resolve_package_path(
        "iiwa_config", "config/moveit/planning_profile.yaml"
    )
    with open(resolved, encoding="utf-8") as handle:
        return yaml.safe_load(handle) or {}


def load_setting_profile(path: str | None = None) -> dict:
    """Загружает базовый профиль настроек iiwa_config."""
    resolved = Path(path) if path else resolve_package_path(
        "iiwa_config", "config/setting.yaml"
    )
    with open(resolved, encoding="utf-8") as handle:
        return yaml.safe_load(handle) or {}


def load_tools_registry(path: str | None = None) -> dict:
    """Загружает реестр инструментов tools.yaml."""
    resolved = Path(path) if path else resolve_package_path(
        "iiwa_config", "config/tools.yaml"
    )
    with open(resolved, encoding="utf-8") as handle:
        data = yaml.safe_load(handle) or {}
    tools = data.get("tools", {}) if isinstance(data, dict) else {}
    return tools if isinstance(tools, dict) else {}


def load_camera_profiles() -> list[dict]:
    """Загружает профили камер из каталога iiwa_config/config/cameras."""
    directory = resolve_package_path("iiwa_config", "config/cameras")
    profiles: list[dict] = []
    if not directory.is_dir():
        return profiles
    for path in sorted(directory.glob("*.yaml")):
        try:
            with open(path, encoding="utf-8") as handle:
                data = yaml.safe_load(handle) or {}
        except Exception:
            continue
        if not isinstance(data, dict) or not data.get("id"):
            continue
        profiles.append(data)
    return profiles
