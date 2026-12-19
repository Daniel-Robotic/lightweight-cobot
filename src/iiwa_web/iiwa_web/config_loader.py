from __future__ import annotations

import xml.etree.ElementTree as ET
import yaml
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Optional


@dataclass
class FieldDef:
    name: str
    type: str  # string | float | int | bool | float_array
    required: bool = False
    default: Any = None
    description: str = ""
    min: Optional[float] = None
    max: Optional[float] = None
    length: Optional[int] = None
    choices: Optional[list] = None
    normalize: Optional[str] = None   # "lower" | "upper"
    joint_limits: bool = False


@dataclass
class EndpointDef:
    path: str
    method: str           # GET | POST
    type: str             # topic | service | action | tf
    ros_name: str = ""
    msg_type: str = ""
    summary: str = ""
    description: str = ""
    tags: list = field(default_factory=list)
    fields: list = field(default_factory=list)          # topic: поля ответа
    response_fields: list = field(default_factory=list) # service/action: поля ответа
    request_fields: list[FieldDef] = field(default_factory=list)
    timeout: float = 5.0
    deprecated: bool = False
    enabled: bool = True
    parent_frame: str = ""  # tf: родительский фрейм
    child_frame: str = ""   # tf: дочерний фрейм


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


def load_api_config(
    path: str | None = None,
    package: str = "iiwa_config",
    relative: str = "config/api_endpoints.yaml",
) -> list[EndpointDef]:
    """Загружает описания эндпоинтов из YAML и возвращает список EndpointDef."""
    resolved = Path(path) if path else resolve_package_path(package, relative)
    with open(resolved) as f:
        data = yaml.safe_load(f)

    endpoints: list[EndpointDef] = []
    for ep in data.get("endpoints", []):
        if not ep.get("enabled", True):
            continue

        request_fields = [
            FieldDef(
                name=rf["name"],
                type=rf["type"],
                required=rf.get("required", False),
                default=rf.get("default"),
                description=rf.get("description", ""),
                min=rf.get("min"),
                max=rf.get("max"),
                length=rf.get("length"),
                choices=rf.get("choices"),
                normalize=rf.get("normalize"),
                joint_limits=rf.get("joint_limits", False),
            )
            for rf in ep.get("request_fields", [])
        ]

        endpoints.append(EndpointDef(
            path=ep["path"],
            method=ep["method"].upper(),
            type=ep["type"],
            ros_name=ep.get("ros_name", ""),
            msg_type=ep.get("msg_type", ""),
            summary=ep.get("summary", ""),
            description=ep.get("description", ""),
            tags=ep.get("tags", []),
            fields=ep.get("fields", []),
            response_fields=ep.get("response_fields", []),
            request_fields=request_fields,
            timeout=ep.get("timeout", 5.0),
            deprecated=ep.get("deprecated", False),
            parent_frame=ep.get("parent_frame", ""),
            child_frame=ep.get("child_frame", ""),
        ))

    return endpoints


@dataclass
class NamedPosition:
    name: str
    group: str
    joints: dict[str, float]
    description: str = ""


def load_named_positions(
    srdf_path: str | None = None,
    meta_path: str | None = None,
    package: str = "iiwa_config",
    srdf_relative: str = "config/moveit/iiwa7.srdf",
    meta_relative: str = "config/moveit/named_positions_meta.yaml",
) -> list[NamedPosition]:
    """Загружает именованные позиции из SRDF и объединяет с описаниями из YAML."""
    resolved_srdf = Path(srdf_path) if srdf_path else resolve_package_path(package, srdf_relative)
    resolved_meta = Path(meta_path) if meta_path else resolve_package_path(package, meta_relative)

    tree = ET.parse(resolved_srdf)
    root = tree.getroot()

    descriptions: dict[str, str] = {}
    if resolved_meta.exists():
        with open(resolved_meta) as f:
            meta = yaml.safe_load(f) or {}
        for name, attrs in meta.get("named_positions", {}).items():
            descriptions[name] = attrs.get("description", "")

    positions: list[NamedPosition] = []
    for gs in root.findall("group_state"):
        name = gs.get("name", "")
        group = gs.get("group", "")
        joints = {
            j.get("name"): float(j.get("value", 0))
            for j in gs.findall("joint")
        }
        positions.append(NamedPosition(
            name=name,
            group=group,
            joints=joints,
            description=descriptions.get(name, ""),
        ))

    return positions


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


def load_api_catalog(path: str | None = None) -> dict:
    """Загружает описание каталога /api/v1 из api_endpoints.yaml."""
    resolved = Path(path) if path else resolve_package_path(
        "iiwa_config", "config/api_endpoints.yaml"
    )
    with open(resolved, encoding="utf-8") as handle:
        data = yaml.safe_load(handle) or {}
    return data if isinstance(data, dict) else {}
