"""Геометрические операции сцены: позы, SDF и проверка коллизий.

Модуль не зависит от ROS и Gazebo во время импорта: он содержит чистые
вычисления для преобразования поз между кадром планирования и Gazebo,
разбора статических объектов мира SDF и проверки пересечения пути TCP
с объектами сцены.
"""

from __future__ import annotations

import hashlib
import math
import re
import xml.etree.ElementTree as ET


SHAPES = ("box", "cylinder", "sphere")
PRIMITIVE_BOX = 1
PRIMITIVE_SPHERE = 2
PRIMITIVE_CYLINDER = 3


def _finite(value: float) -> bool:
    """Проверяет конечность числа."""
    return isinstance(value, (int, float)) and math.isfinite(float(value))


def identity_pose() -> list[float]:
    """Возвращает единичную позу [x, y, z, qx, qy, qz, qw]."""
    return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]


def quat_normalize(q: list[float] | tuple[float, ...]) -> list[float]:
    """Нормирует кватернион, возвращая нулевой поворот при нулевой норме."""
    norm = math.sqrt(sum(float(v) * float(v) for v in q))
    if norm < 1e-12:
        return [0.0, 0.0, 0.0, 1.0]
    return [float(v) / norm for v in q]


def quat_mul(a: list[float] | tuple[float, ...], b: list[float] | tuple[float, ...]) -> list[float]:
    """Умножает два кватерниона в порядке [x, y, z, w]."""
    ax, ay, az, aw = (float(v) for v in a)
    bx, by, bz, bw = (float(v) for v in b)
    return [
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ]


def quat_inverse(q: list[float] | tuple[float, ...]) -> list[float]:
    """Возвращает обратный кватернион."""
    x, y, z, w = quat_normalize(q)
    return [-x, -y, -z, w]


def quat_rotate(q: list[float] | tuple[float, ...], v: list[float] | tuple[float, ...]) -> list[float]:
    """Поворачивает вектор кватернионом."""
    x, y, z, w = quat_normalize(q)
    vx, vy, vz = (float(c) for c in v)
    # Поворот вектора: v' = q * (v, 0) * q^-1.
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return [
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    ]


def rpy_to_quat(roll: float, pitch: float, yaw: float) -> list[float]:
    """Преобразует углы Эйлера XYZ (roll, pitch, yaw) в кватернион."""
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return quat_normalize([
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    ])


def pose_compose(
    parent: list[float] | tuple[float, ...],
    child: list[float] | tuple[float, ...],
) -> list[float]:
    """Композиция поз: поза child в системе координат parent."""
    px, py, pz = float(parent[0]), float(parent[1]), float(parent[2])
    pq = quat_normalize(parent[3:7])
    cx, cy, cz = float(child[0]), float(child[1]), float(child[2])
    rotated = quat_rotate(pq, [cx, cy, cz])
    q = quat_mul(pq, child[3:7])
    return [px + rotated[0], py + rotated[1], pz + rotated[2], *q]


def pose_inverse(pose: list[float] | tuple[float, ...]) -> list[float]:
    """Возвращает обратную позу."""
    q = quat_normalize(pose[3:7])
    qi = quat_inverse(q)
    pos = [-float(pose[0]), -float(pose[1]), -float(pose[2])]
    inv_pos = quat_rotate(qi, pos)
    return [*inv_pos, *qi]


def transform_pose(
    pose: list[float] | tuple[float, ...],
    parent_from_child: list[float] | tuple[float, ...],
) -> list[float]:
    """Переводит позу из дочерней системы в родительскую."""
    return pose_compose(parent_from_child, pose)


def parse_pose_text(text: str, *, default: list[float] | None = None) -> list[float]:
    """Разбирает строку позы из настроек или SDF.

    Поддерживаются шесть чисел (x y z roll pitch yaw) и семь чисел
    (x y z qx qy qz qw). При пустой строке возвращается default.
    """
    if text is None or not str(text).strip():
        if default is not None:
            return list(default)
        raise ValueError("Пустая поза")
    values = [float(part) for part in str(text).replace(",", " ").split()]
    if len(values) == 6:
        x, y, z, roll, pitch, yaw = values
        return [x, y, z, *rpy_to_quat(roll, pitch, yaw)]
    if len(values) == 7:
        x, y, z, qx, qy, qz, qw = values
        return [x, y, z, *quat_normalize([qx, qy, qz, qw])]
    raise ValueError(f"Ожидалось 6 или 7 чисел позы, получено: {text!r}")


def normalize_dimensions(shape: str, dimensions: list[float]) -> list[float]:
    """Проверяет и нормализует размеры объекта согласно форме."""
    shape = shape.strip().lower()
    if shape not in SHAPES:
        raise ValueError(f"Неизвестная форма объекта: {shape!r}")
    if len(dimensions) != 3:
        raise ValueError("Размеры объекта должны содержать три числа")
    x, y, z = (float(v) for v in dimensions)
    if not all(_finite(v) for v in (x, y, z)):
        raise ValueError("Размеры объекта должны быть конечными числами")
    if shape == "box":
        if x <= 0.0 or y <= 0.0 or z <= 0.0:
            raise ValueError("Размеры параллелепипеда должны быть положительными")
        return [x, y, z]
    if shape == "cylinder":
        if x <= 0.0 or z <= 0.0:
            raise ValueError("Диаметр и высота цилиндра должны быть положительными")
        if y <= 0.0:
            y = x
        if abs(y - x) > 1e-9:
            raise ValueError("Цилиндр должен иметь одинаковый диаметр по x и y")
        return [x, x, z]
    if x <= 0.0:
        raise ValueError("Диаметр сферы должен быть положительным")
    if y <= 0.0:
        y = x
    if z <= 0.0:
        z = x
    if abs(y - x) > 1e-9 or abs(z - x) > 1e-9:
        raise ValueError("Сфера должна иметь одинаковый диаметр по всем осям")
    return [x, x, x]


def sanitize_gazebo_name(stable_id: str) -> str:
    """Формирует уникальное и допустимое имя сущности Gazebo для id."""
    safe = re.sub(r"[^A-Za-z0-9_]", "_", stable_id).strip("_") or "object"
    digest = hashlib.sha1(stable_id.encode("utf-8")).hexdigest()[:8]
    return f"iiwa_obstacle_{safe}_{digest}"


def generate_sdf_model(name: str, shape: str, dimensions: list[float], static: bool) -> str:
    """Создаёт SDF-строку модели препятствия для SpawnEntity."""
    if shape == "box":
        geometry = (
            f"<box><size>{dimensions[0]:.9g} {dimensions[1]:.9g} "
            f"{dimensions[2]:.9g}</size></box>"
        )
    elif shape == "cylinder":
        radius = dimensions[0] / 2.0
        geometry = (
            f"<cylinder><radius>{radius:.9g}</radius>"
            f"<length>{dimensions[2]:.9g}</length></cylinder>"
        )
    elif shape == "sphere":
        radius = dimensions[0] / 2.0
        geometry = f"<sphere><radius>{radius:.9g}</radius></sphere>"
    else:
        raise ValueError(f"Неизвестная форма объекта: {shape!r}")
    static_text = "true" if static else "false"
    return (
        '<?xml version="1.0"?>'
        '<sdf version="1.6">'
        f'<model name="{name}">'
        f"<static>{static_text}</static>"
        '<link name="link">'
        '<collision name="collision">'
        f"<geometry>{geometry}</geometry>"
        "</collision>"
        '<visual name="visual">'
        f"<geometry>{geometry}</geometry>"
        "<material><ambient>0.8 0.3 0.2 1</ambient>"
        "<diffuse>0.8 0.3 0.2 1</diffuse></material>"
        "</visual>"
        "</link>"
        "</model>"
        "</sdf>"
    )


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
                shape, dimensions = parsed
                gz_pose = pose_compose(
                    model_pose,
                    pose_compose(link_pose, collision_pose),
                )
                planning_pose = pose_compose(inverse_base, gz_pose)
                primitives.append({
                    "shape": shape,
                    "dimensions": normalize_dimensions(shape, dimensions),
                    "pose": planning_pose,
                    "frame_id": planning_frame,
                    "name": f"{name}:{collision.get('name', 'collision')}",
                })
        if primitives:
            objects[name] = primitives
    return objects


def object_to_box_half_extents(shape: str, dimensions: list[float]) -> list[float]:
    """Возвращает полуразмеры ограничивающего параллелепипеда объекта."""
    if shape == "box":
        return [dimensions[0] / 2.0, dimensions[1] / 2.0, dimensions[2] / 2.0]
    if shape == "cylinder":
        return [dimensions[0] / 2.0, dimensions[1] / 2.0, dimensions[2] / 2.0]
    if shape == "sphere":
        return [dimensions[0] / 2.0, dimensions[0] / 2.0, dimensions[0] / 2.0]
    raise ValueError(f"Неизвестная форма объекта: {shape!r}")


def _segment_intersects_aabb(
    start: list[float],
    end: list[float],
    half_extents: list[float],
    radius: float,
) -> bool:
    """Проверяет пересечение отрезка с параллелепипедом, расширенным радиусом."""
    t_min = 0.0
    t_max = 1.0
    for axis in range(3):
        origin = start[axis]
        delta = end[axis] - origin
        low = -half_extents[axis] - radius
        high = half_extents[axis] + radius
        if abs(delta) < 1e-12:
            if origin < low or origin > high:
                return False
            continue
        t1 = (low - origin) / delta
        t2 = (high - origin) / delta
        if t1 > t2:
            t1, t2 = t2, t1
        t_min = max(t_min, t1)
        t_max = min(t_max, t2)
        if t_min > t_max:
            return False
    return t_max >= 0.0 and t_min <= 1.0


def check_path_collision(
    poses: list[list[float]],
    radius: float,
    colliders: list[dict],
) -> str | None:
    """Возвращает id первого объекта, пересекающего путь TCP, или None.

    Каждый collider содержит id, shape, dimensions и pose в кадре планирования.
    Цилиндр и сфера проверяются по ограничивающему параллелепипеду,
    расширенному радиусом; для параллелепипеда проверка точная в его локальном
    кадре с учётом поворота.
    """
    if not poses:
        return None
    radius = max(0.0, float(radius))
    for collider in colliders:
        inv_pose = pose_inverse(collider["pose"])
        half = object_to_box_half_extents(collider["shape"], collider["dimensions"])
        local_points = [
            pose_compose(inv_pose, pose)[:3]
            for pose in poses
        ]
        if len(local_points) == 1:
            if _segment_intersects_aabb(local_points[0], local_points[0], half, radius):
                return collider["id"]
            continue
        for index in range(len(local_points) - 1):
            if _segment_intersects_aabb(
                local_points[index],
                local_points[index + 1],
                half,
                radius,
            ):
                return collider["id"]
    return None
