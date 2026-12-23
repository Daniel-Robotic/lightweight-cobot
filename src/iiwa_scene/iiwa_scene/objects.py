"""Преобразования объектов сцены, проверка геометрии и маркеры RViz2."""

from __future__ import annotations

import copy
import math
import zlib

from builtin_interfaces.msg import Time as TimeMsg
from geometry_msgs.msg import Pose, Vector3
from iiwa_msgs.msg import SceneObject
from iiwa_utils import scene_geometry as geo
from shape_msgs.msg import SolidPrimitive
from visualization_msgs.msg import Marker, MarkerArray


def identity_pose() -> list[float]:
    """Возвращает единичную позу [x, y, z, qx, qy, qz, qw]."""
    return geo.identity_pose()


def pose_msg_to_list(pose: Pose, *, label: str = "поза") -> list[float]:
    """Преобразует geometry_msgs/Pose в нормированный список семи чисел."""
    values = [
        float(pose.position.x),
        float(pose.position.y),
        float(pose.position.z),
        float(pose.orientation.x),
        float(pose.orientation.y),
        float(pose.orientation.z),
        float(pose.orientation.w),
    ]
    try:
        return geo.normalize_pose_values(values, label=label)
    except ValueError as exc:
        raise ValueError(str(exc)) from exc


def pose_list_to_msg(values: list[float]) -> Pose:
    """Создаёт geometry_msgs/Pose из списка [x, y, z, qx, qy, qz, qw]."""
    normalized = geo.normalize_pose_values(values)
    pose = Pose()
    pose.position.x = normalized[0]
    pose.position.y = normalized[1]
    pose.position.z = normalized[2]
    pose.orientation.x = normalized[3]
    pose.orientation.y = normalized[4]
    pose.orientation.z = normalized[5]
    pose.orientation.w = normalized[6]
    return pose


def stamp_tuple(sec: int, nanosec: int) -> tuple[int, int]:
    """Проверяет и возвращает пару (sec, nanosec)."""
    sec = int(sec)
    nanosec = int(nanosec)
    if sec < 0 or nanosec < 0 or nanosec >= 1_000_000_000:
        raise ValueError("Метка времени позы должна быть неотрицательной и корректной")
    return sec, nanosec


def stamp_from_msg(stamp: TimeMsg) -> tuple[int, int]:
    """Преобразует builtin_interfaces/Time в пару (sec, nanosec)."""
    return stamp_tuple(int(stamp.sec), int(stamp.nanosec))


def stamp_to_msg(value: tuple[int, int]) -> TimeMsg:
    """Преобразует пару (sec, nanosec) в builtin_interfaces/Time."""
    sec, nanosec = stamp_tuple(value[0], value[1])
    stamp = TimeMsg()
    stamp.sec = sec
    stamp.nanosec = nanosec
    return stamp


def stamp_is_zero(value: tuple[int, int]) -> bool:
    """Проверяет нулевую метку времени."""
    return int(value[0]) == 0 and int(value[1]) == 0


def dimensions_msg(dimensions: list[float]) -> Vector3:
    """Создаёт geometry_msgs/Vector3 размеров."""
    vector = Vector3()
    vector.x = float(dimensions[0])
    vector.y = float(dimensions[1])
    vector.z = float(dimensions[2])
    return vector


def entry_to_object_msg(entry: dict, planning_frame: str = "world") -> SceneObject:
    """Преобразует внутреннее описание объекта в сообщение SceneObject снимка."""
    msg = SceneObject()
    msg.id = str(entry["id"])
    msg.gazebo_name = str(entry.get("gazebo_name", "") or "")
    msg.gazebo_entity_id = int(entry.get("gazebo_entity_id", 0) or 0)
    msg.shape = str(entry["shape"])
    msg.pose = pose_list_to_msg(entry["pose"])
    msg.dimensions = dimensions_msg(entry["dimensions"])
    msg.is_static = bool(entry.get("is_static", True))
    msg.attached = bool(entry.get("attached", False))
    msg.link_name = str(entry.get("link_name", "") or "")
    msg.relative_pose = pose_list_to_msg(
        entry.get("relative_pose", identity_pose())
    )
    msg.frame_id = str(planning_frame)
    msg.stamp = stamp_to_msg(entry.get("stamp", (0, 0)))
    msg.collision_enabled = bool(entry.get("collision_enabled", True))
    return msg


def entry_to_adapter_msg(entry: dict, planning_frame: str = "world") -> SceneObject:
    """Преобразует объект в сообщение для внутреннего адаптера Gazebo."""
    return entry_to_object_msg(entry, planning_frame)


def copy_entry(entry: dict) -> dict:
    """Возвращает глубокую копию внутреннего описания объекта."""
    return copy.deepcopy(entry)


def entries_equal(left: dict, right: dict) -> bool:
    """Сравнивает два описания объекта по значимым свойствам."""
    if str(left.get("id")) != str(right.get("id")):
        return False
    if str(left.get("shape")) != str(right.get("shape")):
        return False
    if bool(left.get("is_static", True)) != bool(right.get("is_static", True)):
        return False
    if bool(left.get("collision_enabled", True)) != bool(right.get("collision_enabled", True)):
        return False
    if bool(left.get("attached", False)) != bool(right.get("attached", False)):
        return False
    if str(left.get("link_name", "")) != str(right.get("link_name", "")):
        return False
    if len(left.get("dimensions", [])) != len(right.get("dimensions", [])):
        return False
    if any(
        abs(float(a) - float(b)) > 1e-9
        for a, b in zip(left.get("dimensions", []), right.get("dimensions", []))
    ):
        return False
    if not geo.pose_close(left.get("pose", identity_pose()), right.get("pose", identity_pose()), 1e-6, 1e-5):
        return False
    left_stamp = left.get("stamp", (0, 0))
    right_stamp = right.get("stamp", (0, 0))
    try:
        if (int(left_stamp[0]), int(left_stamp[1])) != (
            int(right_stamp[0]),
            int(right_stamp[1]),
        ):
            return False
    except (TypeError, ValueError, IndexError):
        return False
    if bool(left.get("attached", False)):
        if not geo.pose_close(
            left.get("relative_pose", identity_pose()),
            right.get("relative_pose", identity_pose()),
            1e-6,
            1e-5,
        ):
            return False
    return True


def primitive_type_and_dimensions(shape: str, dimensions: list[float]) -> tuple[int, list[float]]:
    """Возвращает тип SolidPrimitive и размеры в представлении MoveIt."""
    if shape == "box":
        return SolidPrimitive.BOX, [float(dimensions[0]), float(dimensions[1]), float(dimensions[2])]
    if shape == "cylinder":
        return SolidPrimitive.CYLINDER, [float(dimensions[2]), float(dimensions[0]) / 2.0]
    if shape == "sphere":
        return SolidPrimitive.SPHERE, [float(dimensions[0]) / 2.0]
    raise ValueError(f"Неизвестная форма объекта: {shape!r}")


def make_primitive(shape: str, dimensions: list[float]) -> SolidPrimitive:
    """Создаёт shape_msgs/SolidPrimitive по форме и размерам."""
    primitive = SolidPrimitive()
    primitive_type, values = primitive_type_and_dimensions(shape, dimensions)
    primitive.type = primitive_type
    primitive.dimensions = list(values)
    return primitive


def primitive_matches(actual, shape: str, dimensions: list[float]) -> bool:
    """Проверяет совпадение формы и размеров примитива MoveIt."""
    expected_type, expected_dims = primitive_type_and_dimensions(shape, dimensions)
    if int(actual.type) != int(expected_type):
        return False
    values = [float(v) for v in actual.dimensions]
    if len(values) != len(expected_dims):
        return False
    return all(abs(a - b) <= 1e-6 for a, b in zip(values, expected_dims))


def _marker_type(shape: str) -> int:
    """Возвращает тип маркера RViz2 по форме объекта."""
    if shape == "box":
        return Marker.CUBE
    if shape == "cylinder":
        return Marker.CYLINDER
    if shape == "sphere":
        return Marker.SPHERE
    return Marker.CUBE


def _marker_scale(shape: str, dimensions: list[float]) -> Vector3:
    """Возвращает масштаб маркера по размерам объекта."""
    if shape == "sphere":
        return dimensions_msg([dimensions[0], dimensions[0], dimensions[0]])
    if shape == "cylinder":
        return dimensions_msg([dimensions[0], dimensions[1], dimensions[2]])
    return dimensions_msg(dimensions)


def build_markers(entries: dict[str, dict], planning_frame: str, now_msg: TimeMsg) -> MarkerArray:
    """Собирает полный MarkerArray отключённых коллизий с очисткой пространства."""
    array = MarkerArray()
    cleanup = Marker()
    cleanup.header.frame_id = str(planning_frame)
    cleanup.header.stamp = now_msg
    cleanup.ns = "scene_disabled"
    cleanup.id = 0
    cleanup.action = Marker.DELETEALL
    array.markers.append(cleanup)
    for object_id in sorted(entries):
        entry = entries[object_id]
        if bool(entry.get("collision_enabled", True)):
            continue
        marker = Marker()
        marker.header.frame_id = str(planning_frame)
        marker.header.stamp = now_msg
        marker.ns = "scene_disabled"
        marker.id = int(zlib.crc32(str(object_id).encode("utf-8")) & 0x7FFFFFFF)
        marker.type = _marker_type(str(entry["shape"]))
        marker.action = Marker.ADD
        marker.pose = pose_list_to_msg(entry["pose"])
        marker.scale = _marker_scale(str(entry["shape"]), entry["dimensions"])
        marker.color.r = 1.0
        marker.color.g = 0.55
        marker.color.b = 0.1
        marker.color.a = 0.35
        marker.lifetime.sec = 0
        marker.lifetime.nanosec = 0
        marker.frame_locked = False
        array.markers.append(marker)
    return array

