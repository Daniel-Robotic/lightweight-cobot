"""Общие функции планирования и кинематики iiwa_arm.

Модуль содержит коды ошибок, загрузку профиля, преобразования поз и
геометрические проверки промышленных путей и blending. Все сообщения об
ошибках предназначены для пользователя и написаны на русском языке.
"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import yaml


class PlanningValidationError(RuntimeError):
    """Ошибка проверки запроса с машинным кодом и русской причиной."""

    def __init__(self, code: str, message: str):
        self.code = code
        self.message = message
        super().__init__(message)


class PlanningCode:
    """Стабильные машинные коды сервисов планирования и кинематики."""

    OK = "OK"
    REGISTRY_UNAVAILABLE = "REGISTRY_UNAVAILABLE"
    PLANNER_SELECTION_REQUIRED = "PLANNER_SELECTION_REQUIRED"
    PLANNER_NOT_FOUND = "PLANNER_NOT_FOUND"
    PLANNER_INCOMPATIBLE = "PLANNER_INCOMPATIBLE"
    PLANNER_GOAL_UNSUPPORTED = "PLANNER_GOAL_UNSUPPORTED"
    DUPLICATE_PLANNER = "DUPLICATE_PLANNER"
    INVALID_REQUEST = "INVALID_REQUEST"
    INVALID_TIMEOUT = "INVALID_TIMEOUT"
    INVALID_GOAL_TYPE = "INVALID_GOAL_TYPE"
    INVALID_SCALING = "INVALID_SCALING"
    INVALID_JOINT_POSITIONS = "INVALID_JOINT_POSITIONS"
    INVALID_POSE = "INVALID_POSE"
    INVALID_START_STATE = "INVALID_START_STATE"
    INVALID_SEQUENCE = "INVALID_SEQUENCE"
    INVALID_SEGMENT_MOTION = "INVALID_SEGMENT_MOTION"
    CIRC_GEOMETRY_REQUIRED = "CIRC_GEOMETRY_REQUIRED"
    CIRC_GEOMETRY_INVALID = "CIRC_GEOMETRY_INVALID"
    BLEND_RADIUS_INVALID = "BLEND_RADIUS_INVALID"
    LAST_BLEND_RADIUS_NOT_ZERO = "LAST_BLEND_RADIUS_NOT_ZERO"
    BLEND_RADII_OVERLAP = "BLEND_RADII_OVERLAP"
    CARTESIAN_PATH_PARTIAL = "CARTESIAN_PATH_PARTIAL"
    CARTESIAN_PATH_FAILED = "CARTESIAN_PATH_FAILED"
    PLANNER_TIMEOUT = "PLANNER_TIMEOUT"
    PLANNING_FAILED = "PLANNING_FAILED"
    RUCKIG_FAILED = "RUCKIG_FAILED"
    LIMIT_VIOLATION = "LIMIT_VIOLATION"
    COLLISION_AFTER_SMOOTHING = "COLLISION_AFTER_SMOOTHING"
    STALE_SCENE_REVISION = "STALE_SCENE_REVISION"
    STALE_SCENE_EPOCH = "STALE_SCENE_EPOCH"
    SCENE_STALE = "SCENE_STALE"
    INVALID_SCENE_VERSION = "INVALID_SCENE_VERSION"
    SCENE_STATE_UNAVAILABLE = "SCENE_STATE_UNAVAILABLE"
    UNKNOWN_FRAME = "UNKNOWN_FRAME"
    UNKNOWN_LINK = "UNKNOWN_LINK"
    IK_UNREACHABLE = "IK_UNREACHABLE"
    IK_COLLISION = "IK_COLLISION"
    IK_ACCURACY = "IK_ACCURACY"
    STATE_COLLISION = "STATE_COLLISION"
    SINGULAR_CONFIGURATION = "SINGULAR_CONFIGURATION"
    LIMIT_VIOLATION_STATE = "LIMIT_VIOLATION_STATE"


DEFAULT_PROFILE = {
    "planning": {
        "planning_group": "iiwa_arm",
        "pose_link": "tcp",
        "planning_frame": "world",
        "default_frame": "base_link",
        "planning_time": 2.0,
        "min_timeout": 0.01,
        "max_timeout": 60.0,
        "planning_attempts": 1,
        "velocity_scaling": 0.3,
        "acceleration_scaling": 0.3,
        "max_velocity_scaling": 1.0,
        "max_acceleration_scaling": 1.0,
        "min_cartesian_fraction": 0.999,
        "cartesian_max_step": 0.01,
        "singularity_min_singular_value": 0.05,
    },
    "kinematics": {
        "group": "iiwa_arm",
        "pose_link": "tcp",
        "max_position_error": 0.001,
        "max_orientation_error": 0.01,
        "singularity_min_singular_value": 0.05,
        "ik_timeout": 0.2,
        "ik_attempts": 3,
    },
    "ruckig": {
        "velocity_scaling": 0.3,
        "acceleration_scaling": 0.3,
        "mitigate_overshoot": True,
        "overshoot_threshold": 0.01,
        "limit_tolerance": 1e-3,
    },
}


def _merge(defaults: dict, overrides: dict) -> dict:
    """Рекурсивно объединяет значения профиля по умолчанию с файлом."""
    result = dict(defaults)
    for key, value in (overrides or {}).items():
        if isinstance(value, dict) and isinstance(result.get(key), dict):
            result[key] = _merge(result[key], value)
        else:
            result[key] = value
    return result


def load_planning_profile(path: str | Path | None) -> dict:
    """Загружает профиль планирования и подставляет значения по умолчанию."""
    data = {}
    if path:
        profile_path = Path(path)
        if profile_path.is_file():
            loaded = yaml.safe_load(profile_path.read_text(encoding="utf-8"))
            if isinstance(loaded, dict):
                data = loaded
    merged = _merge(DEFAULT_PROFILE, data)
    return merged


def is_finite_number(value) -> bool:
    """Проверяет конечность вещественного значения."""
    try:
        return math.isfinite(float(value))
    except (TypeError, ValueError):
        return False


def check_joint_vector(values, code: str = PlanningCode.INVALID_JOINT_POSITIONS) -> list[float]:
    """Проверяет, что передано ровно семь конечных положений суставов."""
    result = [float(value) for value in values]
    if len(result) != 7:
        raise PlanningValidationError(code, f"Ожидалось 7 положений суставов, получено {len(result)}")
    if not all(math.isfinite(value) for value in result):
        raise PlanningValidationError(code, "Положения суставов содержат нечисловое значение")
    return result


def check_quaternion(quaternion) -> tuple[float, float, float, float]:
    """Нормализует и проверяет кватернион geometry_msgs/Quaternion."""
    values = [float(quaternion.x), float(quaternion.y), float(quaternion.z), float(quaternion.w)]
    if not all(math.isfinite(value) for value in values):
        raise PlanningValidationError(PlanningCode.INVALID_POSE, "Кватернион позы содержит нечисловое значение")
    norm = math.sqrt(sum(value * value for value in values))
    if norm < 1e-9:
        raise PlanningValidationError(PlanningCode.INVALID_POSE, "Кватернион позы имеет нулевую длину")
    return tuple(value / norm for value in values)


def check_pose(pose) -> None:
    """Проверяет конечность координат и ориентацию geometry_msgs/Pose."""
    position = [pose.position.x, pose.position.y, pose.position.z]
    if not all(is_finite_number(value) for value in position):
        raise PlanningValidationError(PlanningCode.INVALID_POSE, "Позиция позы содержит нечисловое значение")
    check_quaternion(pose.orientation)


def quaternion_to_matrix(quaternion) -> np.ndarray:
    """Преобразует кватернион в матрицу поворота 3×3."""
    x, y, z, w = check_quaternion(quaternion)
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ], dtype=float)


def matrix_to_quaternion(rotation: np.ndarray) -> tuple[float, float, float, float]:
    """Преобразует матрицу поворота 3×3 в кватернион (x, y, z, w)."""
    matrix = np.asarray(rotation, dtype=float)
    trace = float(np.trace(matrix))
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * scale
        x = (matrix[2, 1] - matrix[1, 2]) / scale
        y = (matrix[0, 2] - matrix[2, 0]) / scale
        z = (matrix[1, 0] - matrix[0, 1]) / scale
    elif matrix[0, 0] > matrix[1, 1] and matrix[0, 0] > matrix[2, 2]:
        scale = math.sqrt(1.0 + matrix[0, 0] - matrix[1, 1] - matrix[2, 2]) * 2.0
        w = (matrix[2, 1] - matrix[1, 2]) / scale
        x = 0.25 * scale
        y = (matrix[0, 1] + matrix[1, 0]) / scale
        z = (matrix[0, 2] + matrix[2, 0]) / scale
    elif matrix[1, 1] > matrix[2, 2]:
        scale = math.sqrt(1.0 + matrix[1, 1] - matrix[0, 0] - matrix[2, 2]) * 2.0
        w = (matrix[0, 2] - matrix[2, 0]) / scale
        x = (matrix[0, 1] + matrix[1, 0]) / scale
        y = 0.25 * scale
        z = (matrix[1, 2] + matrix[2, 1]) / scale
    else:
        scale = math.sqrt(1.0 + matrix[2, 2] - matrix[0, 0] - matrix[1, 1]) * 2.0
        w = (matrix[1, 0] - matrix[0, 1]) / scale
        x = (matrix[0, 2] + matrix[2, 0]) / scale
        y = (matrix[1, 2] + matrix[2, 1]) / scale
        z = 0.25 * scale
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    return (x / norm, y / norm, z / norm, w / norm)


def pose_to_matrix(pose) -> np.ndarray:
    """Преобразует geometry_msgs/Pose в однородную матрицу 4×4."""
    check_pose(pose)
    matrix = np.eye(4, dtype=float)
    matrix[:3, :3] = quaternion_to_matrix(pose.orientation)
    matrix[:3, 3] = [float(pose.position.x), float(pose.position.y), float(pose.position.z)]
    return matrix


def matrix_to_pose(matrix: np.ndarray, pose) -> None:
    """Заполняет geometry_msgs/Pose из однородной матрицы 4×4."""
    data = np.asarray(matrix, dtype=float)
    pose.position.x = float(data[0, 3])
    pose.position.y = float(data[1, 3])
    pose.position.z = float(data[2, 3])
    x, y, z, w = matrix_to_quaternion(data[:3, :3])
    pose.orientation.x = float(x)
    pose.orientation.y = float(y)
    pose.orientation.z = float(z)
    pose.orientation.w = float(w)


def invert_transform(matrix: np.ndarray) -> np.ndarray:
    """Обращает однородную матрицу преобразования 4×4."""
    data = np.asarray(matrix, dtype=float)
    result = np.eye(4, dtype=float)
    result[:3, :3] = data[:3, :3].T
    result[:3, 3] = -data[:3, :3].T @ data[:3, 3]
    return result


def pose_error(actual, expected) -> tuple[float, float]:
    """Возвращает ошибки положения [м] и ориентации [рад] между позами."""
    dpos = math.sqrt(
        (actual.position.x - expected.position.x) ** 2
        + (actual.position.y - expected.position.y) ** 2
        + (actual.position.z - expected.position.z) ** 2
    )
    a = np.array([
        actual.orientation.x, actual.orientation.y,
        actual.orientation.z, actual.orientation.w,
    ], dtype=float)
    b = np.array([
        expected.orientation.x, expected.orientation.y,
        expected.orientation.z, expected.orientation.w,
    ], dtype=float)
    na = np.linalg.norm(a)
    nb = np.linalg.norm(b)
    if na < 1e-12 or nb < 1e-12:
        return float(dpos), math.pi
    dot = abs(float(np.dot(a / na, b / nb)))
    dot = max(-1.0, min(1.0, dot))
    angle = 2.0 * math.acos(dot)
    return float(dpos), float(angle)


def transform_pose_into_world(pose_stamped, world_from_frame_fn):
    """Переводит PoseStamped из его frame_id в кадр планирования (world)."""
    check_pose(pose_stamped.pose)
    frame = str(pose_stamped.header.frame_id or "").strip()
    pose_matrix = pose_to_matrix(pose_stamped.pose)
    if not frame:
        return pose_matrix
    world_from_frame = world_from_frame_fn(frame)
    return world_from_frame @ pose_matrix


def position_of_pose(pose) -> np.ndarray:
    """Возвращает вектор положения позы."""
    return np.array([pose.position.x, pose.position.y, pose.position.z], dtype=float)


def validate_circ_geometry(
    start_pose,
    goal_pose,
    *,
    has_center: bool,
    center_pose,
    has_intermediate: bool,
    intermediate_pose,
) -> dict:
    """Проверяет геометрию CIRC по центру или промежуточной точке.

    Возвращает словарь с именем ограничения пути ("center" или "interim"),
    точкой ограничения, радиусом сферы для ValidateSolution и длиной дуги.
    """
    check_pose(start_pose)
    check_pose(goal_pose)
    if not has_center and not has_intermediate:
        raise PlanningValidationError(
            PlanningCode.CIRC_GEOMETRY_REQUIRED,
            "Для CIRC обязательны центр окружности или промежуточная точка (center или interim)",
        )
    start = position_of_pose(start_pose)
    goal = position_of_pose(goal_pose)
    if has_center:
        check_pose(center_pose)
        center = position_of_pose(center_pose)
        radius_start = float(np.linalg.norm(start - center))
        radius_goal = float(np.linalg.norm(goal - center))
        if radius_start < 1e-4 or radius_goal < 1e-4:
            raise PlanningValidationError(
                PlanningCode.CIRC_GEOMETRY_INVALID,
                "Центр CIRC совпадает со стартом или целью: радиус дуги равен нулю",
            )
        tolerance = max(1e-3, 0.01 * max(radius_start, radius_goal))
        if abs(radius_start - radius_goal) > tolerance:
            raise PlanningValidationError(
                PlanningCode.CIRC_GEOMETRY_INVALID,
                "Центр CIRC не равноудалён от начальной и конечной точек дуги",
            )
        u = start - center
        v = goal - center
        cosine = float(np.dot(u, v) / (np.linalg.norm(u) * np.linalg.norm(v)))
        angle = math.acos(max(-1.0, min(1.0, cosine)))
        if angle < 1e-5:
            raise PlanningValidationError(
                PlanningCode.CIRC_GEOMETRY_INVALID,
                "Начальная и конечная точки CIRC совпадают; дуга не определена",
            )
        return {
            "name": "center",
            "point": center_pose,
            "radius": float(max(radius_start, radius_goal) + 0.05),
            "arc_length": float(radius_start * angle),
        }
    check_pose(intermediate_pose)
    interim = position_of_pose(intermediate_pose)
    a = float(np.linalg.norm(interim - start))
    b = float(np.linalg.norm(goal - interim))
    c = float(np.linalg.norm(goal - start))
    if min(a, b, c) < 1e-4:
        raise PlanningValidationError(
            PlanningCode.CIRC_GEOMETRY_INVALID,
            "Промежуточная точка CIRC совпадает со стартом, целью или лежит в одной точке",
        )
    cross = np.cross(interim - start, goal - start)
    area2 = float(np.linalg.norm(cross))
    if area2 < 1e-6 * max(1.0, c * c):
        raise PlanningValidationError(
            PlanningCode.CIRC_GEOMETRY_INVALID,
            "Промежуточная точка CIRC лежит на одной прямой со стартом и целью; дуга не определена",
        )
    diameter = a * b * c / area2
    radius = float(diameter / 2.0)
    ratio = max(-1.0, min(1.0, c / max(diameter, 1e-12)))
    angle = 2.0 * math.asin(ratio)
    # Сфера ограничения должна содержать всю дугу, чтобы ValidateSolution не отвергал её.
    constraint_radius = float(max(a, b, c) * 2.0 + 0.1)
    return {
        "name": "interim",
        "point": intermediate_pose,
        "radius": constraint_radius,
        "arc_length": float(radius * angle),
    }


def build_circ_path_constraints(name: str, point_pose, radius: float, frame_id: str, link_name: str):
    """Создаёт moveit_msgs/Constraints для передачи центра/промежуточной точки CIRC."""
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import BoundingVolume, Constraints, PositionConstraint
    from shape_msgs.msg import SolidPrimitive

    constraints = Constraints()
    constraints.name = str(name)
    position = PositionConstraint()
    position.header.frame_id = frame_id
    position.link_name = link_name
    position.weight = 1.0
    volume = BoundingVolume()
    primitive = SolidPrimitive()
    primitive.type = SolidPrimitive.SPHERE
    primitive.dimensions = [float(max(radius, 1e-3))]
    volume.primitives.append(primitive)
    volume.primitive_poses.append(point_pose)
    position.constraint_region = volume
    constraints.position_constraints.append(position)
    return constraints


def validate_last_blend_radius(radii: list[float]) -> None:
    """Проверяет неотрицательность радиусов и нулевой радиус последнего перехода."""
    for index, radius in enumerate(radii):
        if not is_finite_number(radius) or float(radius) < 0.0:
            raise PlanningValidationError(
                PlanningCode.BLEND_RADIUS_INVALID,
                f"Радиус blending сегмента {index} должен быть неотрицательным конечным числом",
            )
    if radii and abs(float(radii[-1])) > 1e-9:
        raise PlanningValidationError(
            PlanningCode.LAST_BLEND_RADIUS_NOT_ZERO,
            "Радиус blending последнего сегмента Motion Sequence должен быть равен нулю",
        )


def check_blend_radii_overlap(lengths: list[float], radii: list[float]) -> None:
    """Отклоняет перекрытие радиусов соседних переходов Motion Sequence.

    Для внутреннего сегмента i (1..n-2) входящий радиус radii[i-1] и
    исходящий радиус radii[i] не должны перекрываться на длине сегмента.
    """
    if len(lengths) != len(radii):
        raise PlanningValidationError(
            PlanningCode.INVALID_SEQUENCE,
            "Число длин сегментов не совпадает с числом радиусов blending",
        )
    for index in range(1, max(1, len(radii) - 1)):
        incoming = float(radii[index - 1])
        outgoing = float(radii[index])
        if incoming <= 0.0 and outgoing <= 0.0:
            continue
        length = float(lengths[index])
        if incoming + outgoing >= length - 1e-9:
            raise PlanningValidationError(
                PlanningCode.BLEND_RADII_OVERLAP,
                f"Радиусы соседних переходов Motion Sequence перекрываются на сегменте {index}: "
                f"{incoming:.3f} + {outgoing:.3f} >= длины {length:.3f}",
            )
    for index, radius in enumerate(radii):
        if float(radius) > 0.0 and len(lengths) > index:
            if float(radius) >= max(float(lengths[index]) - 1e-9, 0.0):
                raise PlanningValidationError(
                    PlanningCode.BLEND_RADII_OVERLAP,
                    f"Радиус blending {float(radius):.3f} превышает длину сегмента {index} "
                    f"({float(lengths[index]):.3f})",
                )
