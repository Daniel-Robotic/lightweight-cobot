"""Геометрические операции сцены без зависимостей от ROS и Gazebo.

Модуль содержит проверку формы и размеров объектов, преобразование углов
KUKA ABC (ZYX) в кватернион, композицию поз, проверку пересечения пути TCP
с объектами и общие константы форм. Чистая библиотека используется узлом
сцены, адаптером Gazebo и загрузчиком настроек.
"""

from __future__ import annotations

import math

SHAPES = ("box", "cylinder", "sphere")

# Числовые типы shape_msgs/SolidPrimitive для согласования с MoveIt.
PRIMITIVE_BOX = 1
PRIMITIVE_SPHERE = 2
PRIMITIVE_CYLINDER = 3


def finite_number(value) -> bool:
    """Проверяет, что значение является конечным числом."""
    if isinstance(value, bool):
        return False
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


def identity_pose() -> list[float]:
    """Возвращает единичную позу [x, y, z, qx, qy, qz, qw]."""
    return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]


def quat_normalize(q) -> list[float]:
    """Нормирует кватернион; нулевой кватернион трактуется как единичный."""
    values = [float(v) for v in q]
    norm = math.sqrt(sum(v * v for v in values))
    if norm < 1e-12:
        return [0.0, 0.0, 0.0, 1.0]
    return [v / norm for v in values]


def quat_mul(a, b) -> list[float]:
    """Умножает два кватерниона в порядке [x, y, z, w]."""
    ax, ay, az, aw = (float(v) for v in a)
    bx, by, bz, bw = (float(v) for v in b)
    return [
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ]


def quat_inverse(q) -> list[float]:
    """Возвращает обратный кватернион."""
    x, y, z, w = quat_normalize(q)
    return [-x, -y, -z, w]


def quat_rotate(q, v) -> list[float]:
    """Поворачивает вектор кватернионом."""
    x, y, z, w = quat_normalize(q)
    vx, vy, vz = (float(c) for c in v)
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


def abc_to_quat(a: float, b: float, c: float) -> list[float]:
    """Преобразует углы KUKA ABC (ZYX: A — рыскание, B — тангаж, C — крен) в кватернион."""
    cr, sr = math.cos(c / 2.0), math.sin(c / 2.0)
    cp, sp = math.cos(b / 2.0), math.sin(b / 2.0)
    cy, sy = math.cos(a / 2.0), math.sin(a / 2.0)
    return quat_normalize([
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    ])


def quat_to_abc(q) -> tuple[float, float, float]:
    """Преобразует кватернион в углы KUKA ABC (ZYX): (A, B, C)."""
    x, y, z, w = quat_normalize(q)
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr, cosr)
    sinp = 2.0 * (w * y - z * x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny, cosy)
    return yaw, pitch, roll


def normalize_pose_values(pose, *, label: str = "поза") -> list[float]:
    """Проверяет конечность и нормирует кватернион позы [x, y, z, qx, qy, qz, qw]."""
    values = [float(v) for v in pose]
    if len(values) != 7:
        raise ValueError(f"Некорректная {label}: ожидалось 7 чисел, получено {len(values)}")
    if not all(math.isfinite(v) for v in values):
        raise ValueError(f"Некорректная {label}: содержит нечисловое значение")
    values[3:7] = quat_normalize(values[3:7])
    return values


def pose_compose(parent, child) -> list[float]:
    """Композиция поз: поза child в системе координат parent."""
    parent_values = normalize_pose_values(parent, label="родительская поза")
    child_values = normalize_pose_values(child, label="дочерняя поза")
    px, py, pz = parent_values[0:3]
    pq = parent_values[3:7]
    cx, cy, cz = child_values[0:3]
    rotated = quat_rotate(pq, [cx, cy, cz])
    q = quat_mul(pq, child_values[3:7])
    return [px + rotated[0], py + rotated[1], pz + rotated[2], *q]


def pose_inverse(pose) -> list[float]:
    """Возвращает обратную позу."""
    values = normalize_pose_values(pose)
    q = values[3:7]
    qi = quat_inverse(q)
    pos = [-values[0], -values[1], -values[2]]
    inv_pos = quat_rotate(qi, pos)
    return [*inv_pos, *qi]


def transform_pose(pose, parent_from_child) -> list[float]:
    """Переводит позу из дочерней системы в родительскую."""
    return pose_compose(parent_from_child, pose)


def parse_pose_text(text: str, *, default: list[float] | None = None) -> list[float]:
    """Разбирает строку позы из настроек или SDF (6 углов XYZ или 7 чисел кватерниона)."""
    if text is None or not str(text).strip():
        if default is not None:
            return list(default)
        raise ValueError("Пустая поза")
    values = [float(part) for part in str(text).replace(",", " ").split()]
    if len(values) == 6:
        x, y, z, roll, pitch, yaw = values
        return [x, y, z, *rpy_to_quat(roll, pitch, yaw)]
    if len(values) == 7:
        return normalize_pose_values(values)
    raise ValueError(f"Ожидалось 6 или 7 чисел позы, получено: {text!r}")


def normalize_dimensions(shape: str, dimensions) -> list[float]:
    """Проверяет и нормализует размеры объекта согласно форме."""
    shape = str(shape or "").strip().lower()
    if shape not in SHAPES:
        raise ValueError(f"Неизвестная форма объекта: {shape!r}")
    values = [float(v) for v in dimensions]
    if len(values) != 3:
        raise ValueError("Размеры объекта должны содержать три числа")
    if not all(finite_number(v) for v in values):
        raise ValueError("Размеры объекта должны быть конечными числами")
    x, y, z = values
    if shape == "box":
        if x <= 0.0 or y <= 0.0 or z <= 0.0:
            raise ValueError("Размеры параллелепипеда должны быть положительными")
        return [x, y, z]
    if shape == "cylinder":
        if x <= 0.0 or y <= 0.0 or z <= 0.0:
            raise ValueError("Диаметр и высота цилиндра должны быть положительными")
        if abs(y - x) > 1e-9:
            raise ValueError("Цилиндр должен иметь одинаковый диаметр по x и y")
        return [x, x, z]
    if x <= 0.0 or y <= 0.0 or z <= 0.0:
        raise ValueError("Диаметр сферы должен быть положительным")
    if abs(y - x) > 1e-9 or abs(z - x) > 1e-9:
        raise ValueError("Сфера должна иметь одинаковый диаметр по всем осям")
    return [x, x, x]


def object_to_box_half_extents(shape: str, dimensions) -> list[float]:
    """Возвращает полуразмеры ограничивающего параллелепипеда объекта."""
    values = [float(v) for v in dimensions]
    if shape == "box":
        return [values[0] / 2.0, values[1] / 2.0, values[2] / 2.0]
    if shape == "cylinder":
        return [values[0] / 2.0, values[1] / 2.0, values[2] / 2.0]
    if shape == "sphere":
        return [values[0] / 2.0, values[2] / 2.0, values[2] / 2.0]
    raise ValueError(f"Неизвестная форма объекта: {shape!r}")


def _segment_intersects_aabb(start, end, half_extents, radius: float) -> bool:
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


def check_path_collision(poses, radius: float, colliders) -> str | None:
    """Возвращает id первого объекта, пересекающего путь TCP, или None."""
    if not poses:
        return None
    radius = max(0.0, float(radius))
    for collider in colliders:
        inv_pose = pose_inverse(collider["pose"])
        half = object_to_box_half_extents(collider["shape"], collider["dimensions"])
        local_points = [pose_compose(inv_pose, pose)[:3] for pose in poses]
        if len(local_points) == 1:
            if _segment_intersects_aabb(local_points[0], local_points[0], half, radius):
                return collider["id"]
            continue
        for index in range(len(local_points) - 1):
            if _segment_intersects_aabb(local_points[index], local_points[index + 1], half, radius):
                return collider["id"]
    return None


def pose_close(actual, expected, pos_tol: float = 1e-3, ang_tol: float = 1e-2) -> bool:
    """Проверяет совпадение поз по положению и ориентации."""
    a = normalize_pose_values(actual)
    e = normalize_pose_values(expected)
    dpos = math.sqrt(sum((a[i] - e[i]) ** 2 for i in range(3)))
    dot = abs(sum(a[3 + i] * e[3 + i] for i in range(4)))
    dot = max(-1.0, min(1.0, dot))
    angle = 2.0 * math.acos(dot)
    return dpos <= pos_tol and angle <= ang_tol
