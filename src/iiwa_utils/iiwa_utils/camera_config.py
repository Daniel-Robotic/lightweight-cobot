"""Чтение конфигурации камер Webots и построение PROTO/URDF.

Модуль не импортирует ROS-узлы и Webots-сервисы, чтобы его можно было
использовать как библиотеку без запуска исполняемых узлов.
"""

import os
from dataclasses import dataclass
from typing import Any, Dict, List, Optional

import yaml


_SKIP_FIELDS = {"ros"}
_CAMERA_BOOL_FIELDS = {"antiAliasing"}
_RANGE_FINDER_BOOL_FIELDS: set = set()


@dataclass(frozen=True)
class RosCfg:
    """Параметры публикации устройства в ROS 2."""

    topic: str
    update_rate: int


@dataclass(frozen=True)
class CameraDeviceCfg:
    """Описание устройства Camera и его ROS-публикации."""

    webots_fields: Dict[str, Any]
    ros: RosCfg


@dataclass(frozen=True)
class RangeFinderDeviceCfg:
    """Описание устройства RangeFinder и его ROS-публикации."""

    webots_fields: Dict[str, Any]
    ros: RosCfg


@dataclass(frozen=True)
class CameraConfig:
    """Конфигурация камеры: имя, положение и устройства."""

    name: str
    translation: str
    rotation: str
    camera: Optional[CameraDeviceCfg]
    range_finder: Optional[RangeFinderDeviceCfg]


def _parse_device_block(
    raw: Optional[Dict[str, Any]],
    bool_fields: set,
    default_topic: str,
    default_rate: int,
) -> Optional[Dict[str, Any]]:
    """Разбирает блок camera или range_finder из YAML.

    Возвращает None, если блок отсутствует.
    """
    if raw is None:
        return None

    ros_raw = raw.get("ros", {})
    ros = RosCfg(
        topic=str(ros_raw.get("topic", default_topic)),
        update_rate=int(ros_raw.get("update_rate", default_rate)),
    )

    webots_fields: Dict[str, Any] = {}
    for key, value in raw.items():
        if key in _SKIP_FIELDS:
            continue
        if key in bool_fields:
            webots_fields[key] = "TRUE" if value else "FALSE"
        else:
            webots_fields[key] = value

    return {"webots_fields": webots_fields, "ros": ros}


def load_camera_config(path: str) -> CameraConfig:
    """Загружает YAML камеры и возвращает CameraConfig."""
    path = os.path.abspath(path)
    if not os.path.exists(path):
        raise FileNotFoundError(f"Файл конфигурации камеры не найден: {path}")

    with open(path, "r", encoding="utf-8") as f:
        raw: Dict[str, Any] = yaml.safe_load(f) or {}

    name = str(raw["name"])
    translation = str(raw["translation"])
    rotation = str(raw["rotation"])

    cam_raw = _parse_device_block(
        raw.get("camera"),
        _CAMERA_BOOL_FIELDS,
        default_topic=f"/{name}/image_raw",
        default_rate=30,
    )
    rf_raw = _parse_device_block(
        raw.get("range_finder"),
        _RANGE_FINDER_BOOL_FIELDS,
        default_topic=f"/{name}/depth/image_raw",
        default_rate=15,
    )

    camera = (
        CameraDeviceCfg(webots_fields=cam_raw["webots_fields"], ros=cam_raw["ros"])
        if cam_raw is not None else None
    )
    range_finder = (
        RangeFinderDeviceCfg(webots_fields=rf_raw["webots_fields"], ros=rf_raw["ros"])
        if rf_raw is not None else None
    )

    return CameraConfig(
        name=name,
        translation=translation,
        rotation=rotation,
        camera=camera,
        range_finder=range_finder,
    )


def _build_device_proto(device_type: str, device_name: str, fields: Dict[str, Any]) -> str:
    """Строит PROTO-строку для Camera или RangeFinder."""
    parts = [f'name "{device_name}"']
    for key, value in fields.items():
        if isinstance(value, str) and value not in ("TRUE", "FALSE"):
            parts.append(f'{key} "{value}"')
        else:
            parts.append(f'{key} {value}')
    return f'{device_type} {{ {" ".join(parts)} }}'


def build_robot_proto(cfg: CameraConfig) -> str:
    """Строит Webots PROTO-строку Robot с Camera и/или RangeFinder.

    Результат передаётся в SpawnNodeFromString.Request.data.
    """
    children: List[str] = []

    if cfg.camera is not None:
        children.append(
            _build_device_proto("Camera", cfg.name, cfg.camera.webots_fields)
        )

    if cfg.range_finder is not None:
        children.append(
            _build_device_proto("RangeFinder", f"{cfg.name}_depth", cfg.range_finder.webots_fields)
        )

    children_str = " ".join(children)

    return (
        f'Robot {{'
        f' name "{cfg.name}_robot"'
        f' translation {cfg.translation}'
        f' rotation {cfg.rotation}'
        f' children [ {children_str} ]'
        f' controller "<extern>"'
        f' }}'
    )


def build_ros_urdf(cfg: CameraConfig) -> str:
    """Строит URDF-строку для WebotsController.

    Описывает ROS-интерфейс Camera и/или RangeFinder.
    """
    devices: List[str] = []

    if cfg.camera is not None:
        ros = cfg.camera.ros
        devices.append(
            f'    <device reference="{cfg.name}" type="Camera">\n'
            f'      <ros>\n'
            f'        <topicName>{ros.topic}</topicName>\n'
            f'        <updateRate>{ros.update_rate}</updateRate>\n'
            f'        <alwaysOn>True</alwaysOn>\n'
            f'        <frameName>{cfg.name}_link</frameName>\n'
            f'      </ros>\n'
            f'    </device>'
        )

    if cfg.range_finder is not None:
        ros = cfg.range_finder.ros
        devices.append(
            f'    <device reference="{cfg.name}_depth" type="RangeFinder">\n'
            f'      <ros>\n'
            f'        <topicName>{ros.topic}</topicName>\n'
            f'        <updateRate>{ros.update_rate}</updateRate>\n'
            f'        <alwaysOn>True</alwaysOn>\n'
            f'        <frameName>{cfg.name}_link</frameName>\n'
            f'      </ros>\n'
            f'    </device>'
        )

    devices_str = "\n".join(devices)

    return (
        f'<?xml version="1.0"?>\n'
        f'<robot name="{cfg.name}_robot">\n'
        f'  <link name="{cfg.name}_link"/>\n'
        f'  <webots>\n'
        f'{devices_str}\n'
        f'  </webots>\n'
        f'</robot>'
    )
