"""Геометрические операции сцены: позы, SDF и проверка коллизий.

Модуль не зависит от ROS и Gazebo во время импорта: он содержит чистые
вычисления для преобразования поз между кадром планирования и Gazebo,
разбора статических объектов мира SDF и проверки пересечения пути TCP
с объектами сцены. Общие геометрические примитивы переиспользуются из
чистой библиотеки ``iiwa_utils.scene_geometry``.
"""

from __future__ import annotations

import hashlib
import re
import xml.etree.ElementTree as ET
from xml.sax.saxutils import escape

from iiwa_utils.scene_geometry import (
    PRIMITIVE_BOX,
    PRIMITIVE_CYLINDER,
    PRIMITIVE_SPHERE,
    SHAPES,
    check_path_collision,
    finite_number,
    identity_pose,
    normalize_dimensions,
    object_to_box_half_extents,
    parse_pose_text,
    pose_close,
    pose_compose,
    pose_inverse,
    quat_inverse,
    quat_mul,
    quat_normalize,
    quat_rotate,
    rpy_to_quat,
    transform_pose,
)


def _finite(value: float) -> bool:
    """Проверяет конечность числа."""
    return finite_number(value)


def sanitize_gazebo_name(stable_id: str) -> str:
    """Формирует уникальное и допустимое имя сущности Gazebo для id."""
    safe = re.sub(r"[^A-Za-z0-9_]", "_", stable_id).strip("_") or "object"
    digest = hashlib.sha1(stable_id.encode("utf-8")).hexdigest()[:8]
    return f"iiwa_obstacle_{safe}_{digest}"


def _primitive_geometry_xml(shape: str, dimensions: list[float]) -> str:
    """Возвращает XML-фрагмент геометрии SDF для примитива."""
    if shape == "box":
        return (
            f"<box><size>{dimensions[0]:.9g} {dimensions[1]:.9g} "
            f"{dimensions[2]:.9g}</size></box>"
        )
    if shape == "cylinder":
        radius = dimensions[0] / 2.0
        return (
            f"<cylinder><radius>{radius:.9g}</radius>"
            f"<length>{dimensions[2]:.9g}</length></cylinder>"
        )
    if shape == "sphere":
        radius = dimensions[0] / 2.0
        return f"<sphere><radius>{radius:.9g}</radius></sphere>"
    raise ValueError(f"Неизвестная форма объекта: {shape!r}")


def _inertia_values(shape: str, dimensions: list[float], mass: float = 1.0) -> tuple[float, float, float]:
    """Вычисляет главные моменты инерции примитива относительно центра масс."""
    if shape == "box":
        x, y, z = (float(v) for v in dimensions[:3])
        ixx = mass * (y * y + z * z) / 12.0
        iyy = mass * (x * x + z * z) / 12.0
        izz = mass * (x * x + y * y) / 12.0
        return ixx, iyy, izz
    if shape == "cylinder":
        radius = float(dimensions[0]) / 2.0
        length = float(dimensions[2])
        ixx = mass * (3.0 * radius * radius + length * length) / 12.0
        izz = mass * radius * radius / 2.0
        return ixx, ixx, izz
    if shape == "sphere":
        radius = float(dimensions[0]) / 2.0
        value = 2.0 * mass * radius * radius / 5.0
        return value, value, value
    raise ValueError(f"Неизвестная форма объекта: {shape!r}")


def _inertial_xml(shape: str, dimensions: list[float]) -> str:
    """Возвращает XML-фрагмент инерции для динамической модели."""
    mass = 1.0
    ixx, iyy, izz = _inertia_values(shape, dimensions, mass)
    return (
        "<inertial>"
        "<pose>0 0 0 0 0 0</pose>"
        f"<mass>{mass:.9g}</mass>"
        "<inertia>"
        f"<ixx>{ixx:.12g}</ixx>"
        f"<ixy>0</ixy>"
        f"<ixz>0</ixz>"
        f"<iyy>{iyy:.12g}</iyy>"
        f"<iyz>0</iyz>"
        f"<izz>{izz:.12g}</izz>"
        "</inertia>"
        "</inertial>"
    )


def generate_sdf_model(
    name: str,
    shape: str,
    dimensions: list[float],
    static: bool,
    collision_enabled: bool = True,
) -> str:
    """Создаёт SDF-строку модели препятствия для SpawnEntity.

    При отключённых коллизиях модель остаётся видимой, но фиксируется
    в пространстве без блока ``<collision>`` и без инерции. Для динамической
    модели с включёнными коллизиями добавляется инерция массы 1 кг, чтобы
    гравитация и контакты Gazebo работали корректно.
    """
    geometry = _primitive_geometry_xml(shape, dimensions)
    collision_enabled = bool(collision_enabled)
    static_effective = bool(static) or not collision_enabled
    static_text = "true" if static_effective else "false"
    safe_name = escape(str(name), {'"': "&quot;"})
    parts = [
        '<?xml version="1.0"?>',
        '<sdf version="1.6">',
        f'<model name="{safe_name}">',
        f"<static>{static_text}</static>",
        '<link name="link">',
    ]
    if not static_effective:
        parts.append(_inertial_xml(shape, dimensions))
    if collision_enabled:
        parts.append(
            '<collision name="collision">'
            f"<geometry>{geometry}</geometry>"
            "</collision>"
        )
    parts.append(
        '<visual name="visual">'
        f"<geometry>{geometry}</geometry>"
        "<material><ambient>0.8 0.3 0.2 1</ambient>"
        "<diffuse>0.8 0.3 0.2 1</diffuse></material>"
        "</visual>"
    )
    parts.append("</link>")
    parts.append("</model>")
    parts.append("</sdf>")
    return "".join(parts)


def parse_sdf_world_name(world_path: str) -> str:
    """Возвращает имя мира из файла SDF."""
    root = ET.parse(world_path).getroot()
    world = root.find("world")
    if world is None or not world.get("name"):
        raise ValueError(f"В файле мира нет <world name=...>: {world_path}")
    return world.get("name")


def _sdf_pose(element: ET.Element | None) -> list[float]:
    """Читает позу SDF у элемента или возвращает единичную позу."""
    if element is None:
        return identity_pose()
    text = (element.text or "").strip()
    return parse_pose_text(text, default=identity_pose())


def _parse_sdf_geometry(geometry: ET.Element | None) -> tuple[str, list[float]] | None:
    """Извлекает примитив box/cylinder/sphere из SDF geometry."""
    if geometry is None:
        return None
    box = geometry.find("box")
    if box is not None:
        size = box.findtext("size", "")
        values = [float(v) for v in size.replace(",", " ").split()]
        if len(values) != 3:
            return None
        return "box", values
    cylinder = geometry.find("cylinder")
    if cylinder is not None:
        radius = float(cylinder.findtext("radius", "0"))
        length = float(cylinder.findtext("length", "0"))
        return "cylinder", [2.0 * radius, 2.0 * radius, length]
    sphere = geometry.find("sphere")
    if sphere is not None:
        radius = float(sphere.findtext("radius", "0"))
        return "sphere", [2.0 * radius, 2.0 * radius, 2.0 * radius]
    return None


def load_static_scene_objects(
    world_path: str,
    robot_base_in_gazebo: list[float] | tuple[float, ...],
    robot_name: str,
    planning_frame: str,
) -> dict[str, list[dict]]:
    """Загружает статические препятствия SDF в кадр планирования.

    Собственные звенья робота и пол не включаются. Для каждого статического
    объекта возвращаются примитивы с позой в кадре planning_frame.
    """
    if not world_path:
        return {}
    root = ET.parse(world_path).getroot()
    world = root.find("world")
    if world is None:
        return {}
    inverse_base = pose_inverse(robot_base_in_gazebo)
    objects: dict[str, list[dict]] = {}
    for model in world.findall("model"):
        name = model.get("name", "").strip()
        if not name or name == robot_name or name == "ground_plane":
            continue
        static_text = (model.findtext("static", "false") or "false").strip().lower()
        if static_text not in ("1", "true"):
            continue
        model_pose = _sdf_pose(model.find("pose"))
        primitives: list[dict] = []
        for link in model.findall("link"):
            link_pose = _sdf_pose(link.find("pose"))
            for collision in link.findall("collision"):
                collision_pose = _sdf_pose(collision.find("pose"))
                parsed = _parse_sdf_geometry(collision.find("geometry"))
                if parsed is None:
                    continue
                shape, raw_dimensions = parsed
                dimensions = normalize_dimensions(shape, raw_dimensions)
                gz_pose = pose_compose(
                    model_pose,
                    pose_compose(link_pose, collision_pose),
                )
                planning_pose = pose_compose(inverse_base, gz_pose)
                primitives.append({
                    "shape": shape,
                    "dimensions": dimensions,
                    "pose": planning_pose,
                    "frame_id": planning_frame,
                    "name": f"{name}:{collision.get('name', 'collision')}",
                })
        if primitives:
            objects[name] = primitives
    return objects


__all__ = [
    "PRIMITIVE_BOX",
    "PRIMITIVE_CYLINDER",
    "PRIMITIVE_SPHERE",
    "SHAPES",
    "_finite",
    "check_path_collision",
    "generate_sdf_model",
    "identity_pose",
    "load_static_scene_objects",
    "normalize_dimensions",
    "object_to_box_half_extents",
    "parse_pose_text",
    "parse_sdf_world_name",
    "pose_close",
    "pose_compose",
    "pose_inverse",
    "quat_inverse",
    "quat_mul",
    "quat_normalize",
    "quat_rotate",
    "rpy_to_quat",
    "sanitize_gazebo_name",
    "transform_pose",
]
