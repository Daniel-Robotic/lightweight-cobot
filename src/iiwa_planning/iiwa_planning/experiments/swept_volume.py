"""Опциональная оценка объёма движения по коллизионной геометрии модели.

Модуль не зависит от ROS. Геометрия подвижных звеньев и установленного
инструмента берётся только из подтверждённой модели и доверенных ресурсов:
примитивы (параллелепипед, цилиндр, сфера) и замкнутые треугольные сетки
STL. Внешние ссылки и произвольные пути не загружаются. Занятость ячейки
определяется по её центру ``origin + h·(index + 0.5)``: центр внутри тела
или на его поверхности считается занятым. Объём — ``N·h³`` по разреженному
множеству целочисленных индексов, включая отрицательные. Оценка
приближённая: проверка центров может терять тонкие элементы.
"""

from __future__ import annotations

import copy
import hashlib
import math
import os
import time
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any, Iterable, Optional

import numpy as np


DEFAULT_LIMITS = {
    "max_poses": 50000,
    "max_cells": 2000000,
    "max_checks": 50000000,
    "max_time_s": 90.0,
}

SURFACE_EPS = 1e-12
INDEX_EPS = 1e-9


class SweptVolumeError(ValueError):
    """Ошибка геометрии объёма движения с машинным кодом и русской причиной."""

    def __init__(self, code: str, message: str):
        self.code = str(code)
        self.message = str(message)
        super().__init__(self.message)


# ---------------------------------------------------------------------------
# Матрицы и преобразования
# ---------------------------------------------------------------------------


def _rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.asarray([[1, 0, 0], [0, cr, -sr], [0, sr, cr]], dtype=float)
    ry = np.asarray([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]], dtype=float)
    rz = np.asarray([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]], dtype=float)
    return rz @ ry @ rx


def _origin_matrix(xyz: Iterable[float], rpy: Iterable[float]) -> np.ndarray:
    x, y, z = (float(v) for v in xyz)
    roll, pitch, yaw = (float(v) for v in rpy)
    matrix = np.eye(4, dtype=float)
    matrix[:3, :3] = _rpy_matrix(roll, pitch, yaw)
    matrix[:3, 3] = [x, y, z]
    return matrix


def _quaternion_matrix(q: Any) -> np.ndarray:
    if isinstance(q, dict):
        if all(key in q for key in ("x", "y", "z", "w")):
            q = [q["x"], q["y"], q["z"], q["w"]]
        elif all(key in q for key in ("qx", "qy", "qz", "qw")):
            q = [q["qx"], q["qy"], q["qz"], q["qw"]]
    values = [float(v) for v in q]
    if len(values) == 4:
        x, y, z, w = values
    else:
        raise SweptVolumeError(
            "INVALID_GEOMETRY", "Кватернион преобразования должен содержать четыре числа"
        )
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 1e-15 or not math.isfinite(norm):
        raise SweptVolumeError("INVALID_GEOMETRY", "Кватернион преобразования нулевой или нечисловой")
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.asarray(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w), 0.0],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w), 0.0],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y), 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ],
        dtype=float,
    )


def pose_to_matrix(value: Any) -> np.ndarray:
    """Преобразует позу или матрицу 4×4 в однородную матрицу."""
    if value is None:
        return np.eye(4, dtype=float)
    if isinstance(value, np.ndarray):
        array = np.asarray(value, dtype=float)
        if array.shape == (4, 4):
            return array.copy()
        if array.size == 16:
            return array.reshape((4, 4)).copy()
        if array.shape == (3, 4):
            matrix = np.eye(4, dtype=float)
            matrix[:3, :4] = array
            return matrix
        raise SweptVolumeError("INVALID_GEOMETRY", "Матрица преобразования должна быть 4×4")
    if isinstance(value, (list, tuple)):
        if len(value) == 4 and all(isinstance(row, (list, tuple, np.ndarray)) for row in value):
            matrix = np.asarray(value, dtype=float)
            if matrix.shape != (4, 4):
                raise SweptVolumeError("INVALID_GEOMETRY", "Матрица преобразования должна быть 4×4")
            return matrix
        if len(value) == 16:
            return np.asarray(value, dtype=float).reshape((4, 4))
        if len(value) == 3 and all(isinstance(v, (int, float)) for v in value):
            matrix = np.eye(4, dtype=float)
            matrix[:3, 3] = np.asarray(value, dtype=float)
            return matrix
        if len(value) == 7:
            matrix = _quaternion_matrix(value[3:7])
            matrix[:3, 3] = np.asarray(value[:3], dtype=float)
            return matrix
    if isinstance(value, dict):
        if "matrix" in value:
            return pose_to_matrix(value["matrix"])
        if "transform" in value:
            return pose_to_matrix(value["transform"])
        position = value.get("position", value.get("translation", {}))
        if isinstance(position, dict):
            xyz = [
                float(position.get("x", 0.0)),
                float(position.get("y", 0.0)),
                float(position.get("z", 0.0)),
            ]
        elif isinstance(position, (list, tuple)):
            xyz = [float(item) for item in position]
        else:
            xyz = [0.0, 0.0, 0.0]
        if len(xyz) < 3:
            raise SweptVolumeError("INVALID_GEOMETRY", "Позиция преобразования должна содержать три координаты")
        orientation = value.get("orientation")
        if orientation is None:
            matrix = np.eye(4, dtype=float)
        else:
            matrix = _quaternion_matrix(orientation)
        matrix[:3, 3] = xyz[:3]
        return matrix
    if all(hasattr(value, key) for key in ("x", "y", "z")):
        matrix = np.eye(4, dtype=float)
        matrix[:3, 3] = [float(getattr(value, "x")), float(getattr(value, "y")), float(getattr(value, "z"))]
        return matrix
    raise SweptVolumeError("INVALID_GEOMETRY", "Не удалось разобрать преобразование геометрии")


def _normalize_scale(value: Any) -> list[float]:
    if value is None:
        return [1.0, 1.0, 1.0]
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        scalar = float(value)
        return [scalar, scalar, scalar]
    if isinstance(value, str):
        parts = [float(item) for item in value.split()]
        if len(parts) == 1:
            return [parts[0]] * 3
        if len(parts) == 3:
            return parts
    if isinstance(value, (list, tuple, np.ndarray)):
        parts = [float(item) for item in value]
        if len(parts) == 1:
            return [parts[0]] * 3
        if len(parts) == 3:
            return parts
    raise SweptVolumeError("INVALID_GEOMETRY", "Масштаб геометрии должен быть одним числом или тремя числами")
    return [1.0, 1.0, 1.0]


def _points_from_arg(value: Any) -> list[list[float]]:
    if isinstance(value, dict):
        return [[float(value.get("x", 0.0)), float(value.get("y", 0.0)), float(value.get("z", 0.0))]]
    if isinstance(value, (list, tuple, np.ndarray)) and len(value) == 3 and all(
        isinstance(item, (int, float)) for item in value
    ):
        return [[float(item) for item in value]]
    return []


# ---------------------------------------------------------------------------
# STL и замкнутая сетка
# ---------------------------------------------------------------------------


def load_stl_triangles(path: Path) -> np.ndarray:
    """Загружает треугольную сетку STL (бинарный или ASCII) в массив (T,3,3)."""
    data = Path(path).read_bytes()
    if len(data) >= 84:
        triangle_count = int.from_bytes(data[80:84], "little")
        if triangle_count > 0 and len(data) == 84 + 50 * triangle_count:
            raw = np.frombuffer(data[84:], dtype=np.uint8).reshape((triangle_count, 50))
            floats = raw[:, 12:48].copy().view("<f4").reshape((triangle_count, 9))
            return floats.astype(float).reshape((triangle_count, 3, 3))
    text = data.decode("utf-8", errors="ignore")
    vertices: list[list[float]] = []
    for line in text.splitlines():
        stripped = line.strip().split()
        if len(stripped) >= 4 and stripped[0].lower() == "vertex":
            try:
                vertices.append([float(stripped[1]), float(stripped[2]), float(stripped[3])])
            except ValueError as exc:
                raise SweptVolumeError("INVALID_MESH", f"Повреждённая сетка STL: {exc}") from exc
    if not vertices or len(vertices) % 3 != 0:
        raise SweptVolumeError("INVALID_MESH", "Сетка STL не содержит корректных треугольников")
    return np.asarray(vertices, dtype=float).reshape((len(vertices) // 3, 3, 3))


def _validate_closed_mesh(triangles: np.ndarray, name: str) -> np.ndarray:
    """Проверяет замкнутость и ориентированность треугольной сетки."""
    if triangles.ndim != 3 or triangles.shape[1:] != (3, 3) or len(triangles) < 4:
        raise SweptVolumeError(
            "UNSUPPORTED_GEOMETRY",
            f"Сетка '{name}' не является замкнутой треугольной меш-моделью",
        )
    if not np.all(np.isfinite(triangles)):
        raise SweptVolumeError("INVALID_MESH", f"Сетка '{name}' содержит нечисловые вершины")
    keys = np.round(triangles, 9)
    directed: dict[tuple, int] = {}
    for triangle in keys:
        for index in range(3):
            a = tuple(triangle[index])
            b = tuple(triangle[(index + 1) % 3])
            if a == b:
                raise SweptVolumeError("UNSUPPORTED_GEOMETRY", f"Сетка '{name}' содержит вырожденный треугольник")
            directed[(a, b)] = directed.get((a, b), 0) + 1
    for (a, b), count in directed.items():
        if count != 1 or directed.get((b, a), 0) != 1:
            raise SweptVolumeError(
                "UNSUPPORTED_GEOMETRY",
                f"Сетка '{name}' не замкнута или имеет несогласованную ориентацию граней",
            )
    volume = float(
        np.sum(
            np.einsum(
                "ij,ij->i",
                triangles[:, 0, :],
                np.cross(triangles[:, 1, :], triangles[:, 2, :]),
            )
        )
        / 6.0
    )
    if abs(volume) <= 1e-15:
        raise SweptVolumeError("UNSUPPORTED_GEOMETRY", f"Сетка '{name}' ограничивает нулевой объём")
    return triangles


def _point_triangle_distance(point: np.ndarray, a: np.ndarray, b: np.ndarray, c: np.ndarray) -> float:
    ab = b - a
    ac = c - a
    ap = point - a
    d1 = float(np.dot(ab, ap))
    d2 = float(np.dot(ac, ap))
    if d1 <= 0.0 and d2 <= 0.0:
        return float(np.linalg.norm(ap))
    bp = point - b
    d3 = float(np.dot(ab, bp))
    d4 = float(np.dot(ac, bp))
    if d3 >= 0.0 and d4 <= d3:
        return float(np.linalg.norm(bp))
    vc = d1 * d4 - d3 * d2
    if vc <= 0.0 and d1 >= 0.0 and d3 <= 0.0:
        v = d1 / (d1 - d3)
        return float(np.linalg.norm(point - (a + v * ab)))
    cp = point - c
    d5 = float(np.dot(ab, cp))
    d6 = float(np.dot(ac, cp))
    if d6 >= 0.0 and d5 <= d6:
        return float(np.linalg.norm(cp))
    vb = d5 * d2 - d1 * d6
    if vb <= 0.0 and d2 >= 0.0 and d6 <= 0.0:
        w = d2 / (d2 - d6)
        return float(np.linalg.norm(point - (a + w * ac)))
    va = d3 * d6 - d5 * d4
    if va <= 0.0 and (d4 - d3) >= 0.0 and (d5 - d6) >= 0.0:
        w = (d4 - d3) / ((d4 - d3) + (d5 - d6))
        return float(np.linalg.norm(point - (b + w * (c - b))))
    denom = va + vb + vc
    if abs(denom) <= 1e-18:
        return float(min(
            np.linalg.norm(ap),
            np.linalg.norm(bp),
            np.linalg.norm(cp),
        ))
    v = vb / denom
    w = vc / denom
    return float(np.linalg.norm(point - (a + ab * v + ac * w)))


def _points_inside_mesh_points(points: np.ndarray, triangles: np.ndarray) -> np.ndarray:
    """Векторизованная проверка точек внутри замкнутой сетки лучом по +X."""
    count = len(points)
    inside = np.zeros(count, dtype=bool)
    if count == 0:
        return inside
    direction = np.asarray([1.0, 0.1234567, 0.3571], dtype=float)
    direction = direction / np.linalg.norm(direction)
    v0 = triangles[:, 0, :]
    v1 = triangles[:, 1, :]
    v2 = triangles[:, 2, :]
    edge1 = v1 - v0
    edge2 = v2 - v0
    h = np.cross(np.broadcast_to(direction, edge2.shape), edge2)
    a = np.einsum("ij,ij->i", edge1, h)
    valid = np.abs(a) > 1e-14
    f = np.zeros_like(a)
    f[valid] = 1.0 / a[valid]
    # Пакетная обработка точек, чтобы не выделять N×T×3 целиком.
    surface_tolerance = 1e-9
    for start in range(0, count, 256):
        block = points[start:start + 256]
        parity = np.zeros(len(block), dtype=bool)
        for triangle_index in range(len(triangles)):
            if not valid[triangle_index]:
                continue
            s = block - v0[triangle_index]
            u = f[triangle_index] * np.einsum("ij,j->i", s, h[triangle_index])
            q = np.cross(s, edge1[triangle_index])
            v = f[triangle_index] * (q @ direction)
            t = f[triangle_index] * (q @ edge2[triangle_index])
            mask = (u >= -1e-12) & (v >= -1e-12) & (u + v <= 1.0 + 1e-12) & (t > 1e-12)
            parity ^= mask
        # Проверка близости к поверхности: центр на поверхности считается внутри.
        for point_index in range(len(block)):
            if parity[point_index]:
                continue
            point = block[point_index]
            for triangle in triangles:
                if _point_triangle_distance(point, triangle[0], triangle[1], triangle[2]) <= surface_tolerance:
                    parity[point_index] = True
                    break
        inside[start:start + len(block)] = parity
    return inside


# ---------------------------------------------------------------------------
# Тела и растрирование
# ---------------------------------------------------------------------------


class Body:
    """Каноническое коллизионное тело с локальным преобразованием."""

    __slots__ = ("name", "link", "kind", "size", "radius", "length", "triangles", "vertices", "local_transform", "scale", "aabb_min", "aabb_max", "scale_factor", "source_uri")

    def __init__(
        self,
        *,
        name: str,
        link: str,
        kind: str,
        local_transform: np.ndarray,
        size: Optional[list[float]] = None,
        radius: Optional[float] = None,
        length: Optional[float] = None,
        triangles: Optional[np.ndarray] = None,
        vertices: Optional[np.ndarray] = None,
        scale: Optional[list[float]] = None,
        source_uri: str = "",
    ):
        self.source_uri = str(source_uri)
        self.name = str(name)
        self.link = str(link)
        self.kind = str(kind)
        self.local_transform = np.asarray(local_transform, dtype=float)
        self.size = size
        self.radius = radius
        self.length = length
        self.triangles = triangles
        self.vertices = vertices
        self.scale = list(scale or [1.0, 1.0, 1.0])
        self.source_uri = source_uri
        if self.kind == "box":
            if not size or len(size) != 3 or any(not math.isfinite(float(v)) or float(v) <= 0.0 for v in size):
                raise SweptVolumeError("INVALID_GEOMETRY", f"Тело '{name}' имеет некорректные размеры параллелепипеда")
            half = np.asarray(size, dtype=float) * np.asarray(self.scale, dtype=float) / 2.0
            self.aabb_min = -half
            self.aabb_max = half
            self.scale_factor = float(np.max(self.scale))
        elif self.kind == "cylinder":
            if radius is None or length is None or float(radius) <= 0.0 or float(length) <= 0.0:
                raise SweptVolumeError("INVALID_GEOMETRY", f"Тело '{name}' имеет некорректные размеры цилиндра")
            self.radius = float(radius) * max(self.scale[0], self.scale[1])
            self.length = float(length) * self.scale[2]
            self.aabb_min = np.asarray([-self.radius, -self.radius, -self.length / 2.0])
            self.aabb_max = np.asarray([self.radius, self.radius, self.length / 2.0])
            self.scale_factor = float(max(self.scale))
        elif self.kind == "sphere":
            if radius is None or float(radius) <= 0.0:
                raise SweptVolumeError("INVALID_GEOMETRY", f"Тело '{name}' имеет некорректный радиус сферы")
            self.radius = float(radius) * float(max(self.scale))
            self.aabb_min = np.asarray([-self.radius] * 3)
            self.aabb_max = np.asarray([self.radius] * 3)
            self.scale_factor = float(max(self.scale))
        elif self.kind == "mesh":
            if triangles is None or len(triangles) == 0:
                raise SweptVolumeError("INVALID_MESH", f"Сетка тела '{name}' пуста")
            self.triangles = np.asarray(triangles, dtype=float) * np.asarray(self.scale, dtype=float)
            vertices = self.triangles.reshape((-1, 3))
            self.aabb_min = np.min(vertices, axis=0)
            self.aabb_max = np.max(vertices, axis=0)
            self.scale_factor = float(max(self.scale))
        else:
            raise SweptVolumeError(
                "UNSUPPORTED_GEOMETRY",
                f"Тело '{name}' имеет неподдерживаемый тип геометрии '{self.kind}'",
            )

    @property
    def aabb_corners_local(self) -> np.ndarray:
        corners = []
        for x in (self.aabb_min[0], self.aabb_max[0]):
            for y in (self.aabb_min[1], self.aabb_max[1]):
                for z in (self.aabb_min[2], self.aabb_max[2]):
                    corners.append([x, y, z, 1.0])
        return np.asarray(corners, dtype=float)

    def contains_local(self, points: np.ndarray) -> np.ndarray:
        if self.kind == "box":
            half = np.asarray(self.size, dtype=float) * np.asarray(self.scale, dtype=float) / 2.0
            return (
                (np.abs(points[:, 0]) <= half[0] + SURFACE_EPS)
                & (np.abs(points[:, 1]) <= half[1] + SURFACE_EPS)
                & (np.abs(points[:, 2]) <= half[2] + SURFACE_EPS)
            )
        if self.kind == "cylinder":
            return (
                (points[:, 0] ** 2 + points[:, 1] ** 2 <= self.radius ** 2 + SURFACE_EPS)
                & (np.abs(points[:, 2]) <= self.length / 2.0 + SURFACE_EPS)
            )
        if self.kind == "sphere":
            return np.sum(points ** 2, axis=1) <= self.radius ** 2 + SURFACE_EPS
        if self.kind == "mesh":
            return _points_inside_mesh_points(points, self.triangles)
        return np.zeros(len(points), dtype=bool)


def _body_from_descriptor(descriptor: dict, *, default_name: str = "body") -> Body:
    if not isinstance(descriptor, dict):
        raise SweptVolumeError("INVALID_GEOMETRY", "Описание тела должно быть объектом")
    name = str(descriptor.get("name") or default_name)
    link = str(descriptor.get("link") or "")
    raw_type = str(
        descriptor.get("type")
        or descriptor.get("kind")
        or descriptor.get("shape")
        or ""
    ).strip().lower()
    if raw_type in ("", "unsupported", "plane", "octree", "cone"):
        raise SweptVolumeError(
            "UNSUPPORTED_GEOMETRY",
            f"Тело '{name}' имеет неподдерживаемый тип геометрии '{raw_type or 'не задан'}'",
        )
    transform_raw = descriptor.get("transform")
    if transform_raw is None:
        transform_raw = descriptor.get("pose")
    if transform_raw is None:
        transform_raw = descriptor.get("local_pose")
    local = pose_to_matrix(transform_raw)
    scale = _normalize_scale(descriptor.get("scale"))
    if raw_type == "box":
        size_raw = descriptor.get("size", descriptor.get("dimensions"))
        if isinstance(size_raw, dict):
            size = [size_raw.get("x"), size_raw.get("y"), size_raw.get("z")]
        else:
            size = size_raw
        return Body(name=name, link=link, kind="box", local_transform=local, size=[float(v) for v in size] if size else None, scale=scale)
    if raw_type == "cylinder":
        radius = descriptor.get("radius")
        length = descriptor.get("length", descriptor.get("height"))
        return Body(name=name, link=link, kind="cylinder", local_transform=local, radius=radius, length=length, scale=scale)
    if raw_type == "sphere":
        return Body(name=name, link=link, kind="sphere", local_transform=local, radius=descriptor.get("radius"), scale=scale)
    if raw_type in ("mesh", "stl"):
        triangles = descriptor.get("triangles")
        if triangles is not None:
            array = np.asarray(triangles, dtype=float)
            if array.ndim != 3 or array.shape[1:] != (3, 3):
                raise SweptVolumeError("INVALID_MESH", f"Сетка тела '{name}' должна содержать треугольники (T,3,3)")
        else:
            vertices = descriptor.get("vertices")
            faces = descriptor.get("faces", descriptor.get("indices"))
            if vertices is None or faces is None:
                raise SweptVolumeError("INVALID_MESH", f"У тела '{name}' отсутствуют вершины или грани сетки")
            verts = np.asarray(vertices, dtype=float)
            face_array = np.asarray(faces, dtype=int)
            if verts.ndim != 2 or verts.shape[1] != 3 or face_array.ndim != 2 or face_array.shape[1] != 3:
                raise SweptVolumeError("INVALID_MESH", f"Сетка тела '{name}' имеет некорректную структуру")
            array = verts[face_array]
        triangles = _validate_closed_mesh(array, name)
        return Body(
            name=name,
            link=link,
            kind="mesh",
            local_transform=local,
            triangles=triangles,
            scale=scale,
            source_uri=str(descriptor.get("source_uri") or descriptor.get("uri") or ""),
        )
    raise SweptVolumeError("UNSUPPORTED_GEOMETRY", f"Тело '{name}' имеет неподдерживаемый тип геометрии '{raw_type}'")


def _limit_value(limits: dict, key: str) -> float:
    value = limits.get(key, DEFAULT_LIMITS[key])
    return float(value)


def _budget_result(
    *,
    reason: str,
    reason_code: str,
    counters: dict,
    voxel_size_m: float,
    origin_m: list[float],
    frame_id: str,
    limits: dict,
) -> dict:
    return {
        "available": False,
        "reason": reason,
        "reason_code": reason_code,
        "unit": "м³",
        "value": None,
        "volume_m3": None,
        "voxel_size_m": float(voxel_size_m),
        "origin_m": [float(v) for v in origin_m],
        "frame_id": str(frame_id),
        "fill_rule": (
            "центр ячейки origin + h·(index + 0.5) внутри замкнутого тела; "
            "центр на поверхности занят"
        ),
        "method": (
            "объединение занятых ячеек разреженным множеством целочисленных "
            "индексов, включая отрицательные; V=N·h³"
        ),
        "approximation": "приближённая оценка: проверка центров может терять тонкие элементы",
        "pose_count": int(counters.get("pose_count", 0)),
        "unique_cells": 0,
        "cell_count": 0,
        "center_checks": int(counters.get("center_checks", 0)),
        "limits": copy.deepcopy(limits),
        "elapsed_s": float(counters.get("elapsed_s", 0.0)),
        "memory_bytes": 0,
        "partial_published": False,
    }


def _voxelize_pose_bodies(
    pose_bodies: Iterable[list[Body]],
    *,
    pose_transforms: Optional[Iterable[Any]] = None,
    voxel_size_m: float,
    origin_m: Iterable[float],
    frame_id: str,
    limits: dict,
    include_cells: bool = False,
    deadline_s: Optional[float] = None,
) -> dict:
    h = float(voxel_size_m)
    origin = [float(v) for v in origin_m]
    if not math.isfinite(h) or h <= 0.0:
        raise SweptVolumeError("INVALID_SWEPT_VOLUME_SETTINGS", "Шаг воксельной сетки должен быть положительным конечным числом")
    if len(origin) != 3 or any(not math.isfinite(v) for v in origin):
        raise SweptVolumeError("INVALID_SWEPT_VOLUME_SETTINGS", "Начало сетки должно содержать три конечные координаты")
    max_poses = int(_limit_value(limits, "max_poses"))
    max_cells = int(_limit_value(limits, "max_cells"))
    max_checks = int(_limit_value(limits, "max_checks"))
    max_time = float(_limit_value(limits, "max_time_s"))
    started = time.monotonic()
    deadline = started + max_time
    if deadline_s is not None:
        deadline = min(deadline, float(deadline_s))
    cells: set[tuple[int, int, int]] = set()
    pose_count = 0
    center_checks = 0
    elapsed = 0.0
    poses = list(pose_bodies) if not isinstance(pose_bodies, list) else pose_bodies
    transformations = list(pose_transforms) if pose_transforms is not None else [None] * len(poses)
    if len(transformations) != len(poses):
        raise SweptVolumeError("INVALID_GEOMETRY", "Число преобразований поз не совпадает с числом поз")

    def fail(reason: str, code: str) -> dict:
        cells.clear()
        counters = {
            "pose_count": pose_count,
            "center_checks": center_checks,
            "elapsed_s": time.monotonic() - started,
        }
        return _budget_result(
            reason=reason,
            reason_code=code,
            counters=counters,
            voxel_size_m=h,
            origin_m=origin,
            frame_id=frame_id,
            limits=limits,
        )

    if len(poses) > max_poses:
        return fail(
            f"превышен предел числа поз для объёма: требуется {len(poses)}, лимит {max_poses}",
            "budget_exceeded",
        )
    try:
        for pose_index, bodies in enumerate(poses):
            pose_count += 1
            elapsed = time.monotonic() - started
            if time.monotonic() > deadline:
                return fail(
                    f"превышен предел времени расчёта объёма {max_time:g} с на позе {pose_index}",
                    "budget_exceeded",
                )
            pose_transform = transformations[pose_index]
            seen_names: set[str] = set()
            for body in bodies:
                if body.name in seen_names:
                    continue
                seen_names.add(body.name)
                if pose_transform is not None:
                    if isinstance(pose_transform, dict):
                        link_matrix = pose_transform.get(body.link)
                        if link_matrix is None:
                            continue
                        matrix = pose_to_matrix(link_matrix) @ body.local_transform
                    else:
                        matrix = pose_to_matrix(pose_transform) @ body.local_transform
                else:
                    matrix = body.local_transform
                rotation = matrix[:3, :3]
                translation = matrix[:3, 3]
                try:
                    inverse_rotation = np.linalg.inv(rotation)
                except np.linalg.LinAlgError as exc:
                    raise SweptVolumeError("INVALID_GEOMETRY", f"Вырожденное преобразование тела '{body.name}'") from exc
                corners_world = (rotation @ body.aabb_corners_local[:, :3].T).T + translation
                aabb_min = np.min(corners_world, axis=0)
                aabb_max = np.max(corners_world, axis=0)
                index_min = [
                    int(math.ceil((aabb_min[axis] - origin[axis]) / h - 0.5 - INDEX_EPS))
                    for axis in range(3)
                ]
                index_max = [
                    int(math.floor((aabb_max[axis] - origin[axis]) / h - 0.5 + INDEX_EPS))
                    for axis in range(3)
                ]
                if any(index_min[axis] > index_max[axis] for axis in range(3)):
                    continue
                x_indices = np.arange(index_min[0], index_max[0] + 1, dtype=np.int64)
                y_indices = np.arange(index_min[1], index_max[1] + 1, dtype=np.int64)
                for z_index in range(index_min[2], index_max[2] + 1):
                    if time.monotonic() > deadline:
                        return fail(
                            f"превышен предел времени расчёта объёма {max_time:g} с",
                            "budget_exceeded",
                        )
                    grid_x, grid_y = np.meshgrid(x_indices, y_indices, indexing="ij")
                    centers = np.empty((grid_x.size, 3), dtype=float)
                    centers[:, 0] = origin[0] + h * (grid_x.reshape(-1) + 0.5)
                    centers[:, 1] = origin[1] + h * (grid_y.reshape(-1) + 0.5)
                    centers[:, 2] = origin[2] + h * (z_index + 0.5)
                    if centers.shape[0] > 0:
                        center_checks += int(centers.shape[0])
                        if center_checks > max_checks:
                            return fail(
                                f"превышен предел проверок центров для объёма: лимит {max_checks}",
                                "budget_exceeded",
                            )
                    local = ((centers - translation) @ inverse_rotation.T)
                    occupied_mask = body.contains_local(local)
                    if np.any(occupied_mask):
                        occupied_x = grid_x.reshape(-1)[occupied_mask]
                        occupied_y = grid_y.reshape(-1)[occupied_mask]
                        for cell_x, cell_y in zip(occupied_x.tolist(), occupied_y.tolist()):
                            cell = (int(cell_x), int(cell_y), int(z_index))
                            if cell not in cells:
                                cells.add(cell)
                                if len(cells) > max_cells:
                                    return fail(
                                        f"превышен предел уникальных ячеек для объёма: лимит {max_cells}",
                                        "budget_exceeded",
                                    )
        elapsed = time.monotonic() - started
        cell_count = len(cells)
        volume = cell_count * h ** 3
        result = {
            "available": True,
            "reason": "",
            "reason_code": "",
            "unit": "м³",
            "value": float(volume),
            "volume_m3": float(volume),
            "voxel_size_m": h,
            "origin_m": origin,
            "frame_id": str(frame_id),
            "fill_rule": (
                "центр ячейки origin + h·(index + 0.5) внутри замкнутого тела; "
                "центр на поверхности занят"
            ),
            "method": (
                "объединение занятых ячеек разреженным множеством целочисленных "
                "индексов, включая отрицательные; V=N·h³"
            ),
            "approximation": (
                "приближённая оценка: проверка центров может терять тонкие элементы; "
                "перекрытия тел не суммируются"
            ),
            "pose_count": pose_count,
            "unique_cells": cell_count,
            "cell_count": cell_count,
            "center_checks": center_checks,
            "limits": copy.deepcopy(limits),
            "elapsed_s": float(elapsed),
            "memory_bytes": int(cell_count * 72),
            "partial_published": False,
        }
        if include_cells or cell_count <= 10000:
            result["cells"] = [list(cell) for cell in sorted(cells)]
        return result
    finally:
        # Явно освобождаем локальное множество при любом исходе.
        if "result" not in locals() or not result.get("available"):
            cells.clear()


def voxelize_bodies(
    bodies: Iterable[Any],
    *,
    voxel_size_m: float = 0.01,
    origin_m: Iterable[float] = (0.0, 0.0, 0.0),
    frame_id: str = "world",
    limits: Optional[dict] = None,
    include_cells: bool = False,
    deadline_s: Optional[float] = None,
) -> dict:
    """Объём объединения занятых ячеек для одного набора мировых тел."""
    body_list = [
        _body_from_descriptor(
            body if isinstance(body, dict) else body,
            default_name=f"body_{index}",
        )
        for index, body in enumerate(list(bodies or []))
    ]
    merged_limits = dict(DEFAULT_LIMITS)
    if limits:
        merged_limits.update(limits)
    return _voxelize_pose_bodies(
        [body_list],
        voxel_size_m=voxel_size_m,
        origin_m=list(origin_m),
        frame_id=frame_id,
        limits=merged_limits,
        include_cells=include_cells,
        deadline_s=deadline_s,
    )


def voxelize_swept(
    bodies: Iterable[dict],
    poses: Iterable[Any],
    *,
    voxel_size_m: float = 0.01,
    origin_m: Iterable[float] = (0.0, 0.0, 0.0),
    frame_id: str = "world",
    limits: Optional[dict] = None,
    include_cells: bool = False,
    deadline_s: Optional[float] = None,
) -> dict:
    """Объём объединения клеток тел по последовательности поз."""
    body_list = [
        _body_from_descriptor(body, default_name=f"body_{index}")
        for index, body in enumerate(list(bodies or []))
    ]
    pose_list = list(poses or [])
    merged_limits = dict(DEFAULT_LIMITS)
    if limits:
        merged_limits.update(limits)
    poses_bodies = [body_list for _ in pose_list]
    return _voxelize_pose_bodies(
        poses_bodies,
        pose_transforms=pose_list,
        voxel_size_m=voxel_size_m,
        origin_m=list(origin_m),
        frame_id=frame_id,
        limits=merged_limits,
        include_cells=include_cells,
        deadline_s=deadline_s,
    )


# ---------------------------------------------------------------------------
# URDF модель и интерполяция
# ---------------------------------------------------------------------------


def _float_attr(element: Any, attribute: str, default: str = "0 0 0") -> list[float]:
    raw = element.get(attribute, default) if element is not None else default
    parts = [float(item) for item in str(raw).split()]
    if len(parts) == 1:
        return [parts[0]]
    while len(parts) < 3:
        parts.append(0.0)
    return parts[:3]


def _resolve_resource_path(uri: str, resolver: Optional[Any] = None) -> Path:
    text = str(uri or "").strip()
    lowered = text.lower()
    if lowered.startswith(("http://", "https://", "data:", "file://")):
        raise SweptVolumeError(
            "UNTRUSTED_RESOURCE",
            f"Геометрия '{text}' недоступна: внешние ссылки запрещены",
        )
    if text.startswith("/") or ".." in Path(text).parts:
        raise SweptVolumeError(
            "UNTRUSTED_RESOURCE",
            f"Геометрия '{text}' недоступна: произвольные пути запрещены",
        )
    if text.startswith("package://"):
        if resolver is not None:
            candidate = Path(resolver(text))
            if candidate.is_file():
                return candidate
        remainder = text[len("package://"):]
        parts = remainder.split("/", 1)
        if len(parts) != 2 or not parts[0] or not parts[1]:
            raise SweptVolumeError("MISSING_RESOURCE", f"Некорректная ссылка ресурса '{text}'")
        package, relative = parts
        candidates: list[Path] = []
        try:
            from ament_index_python.packages import get_package_share_directory

            candidates.append(Path(get_package_share_directory(package)) / relative)
        except Exception:
            pass
        for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
            if prefix:
                candidates.append(Path(prefix) / "share" / package / relative)
                candidates.append(Path(prefix) / "src" / package / relative)
        repo_src = Path(__file__).resolve().parents[3]
        candidates.append(repo_src / package / relative)
        for candidate in candidates:
            if candidate.is_file():
                return candidate
        raise SweptVolumeError(
            "MISSING_RESOURCE",
            f"Ресурс геометрии '{text}' не найден в доверенном хранилище модели",
        )
    # Относительный путь без схемы допускается только внутри доверенного ресурса.
    if resolver is not None:
        candidate = Path(resolver(text))
        if candidate.is_file():
            return candidate
    raise SweptVolumeError(
        "UNTRUSTED_RESOURCE",
        f"Геометрия '{text}' недоступна: разрешены только подтверждённые ресурсы модели",
    )


def _verify_resource_identity(uri: str, resources: list[dict], path: Path) -> dict:
    entries = [item for item in (resources or []) if isinstance(item, dict)]
    matched = None
    for entry in entries:
        entry_uri = str(entry.get("uri") or entry.get("filename") or "")
        entry_name = str(entry.get("name") or "")
        if entry_uri == uri or entry_name == uri:
            matched = entry
            break
    if matched is None:
        raise SweptVolumeError(
            "MISSING_RESOURCE",
            f"Отсутствует идентичность подтверждённого ресурса геометрии '{uri}'",
        )
    if not bool(matched.get("available", True)):
        raise SweptVolumeError(
            "MISSING_RESOURCE",
            str(
                matched.get("missing_reason")
                or f"Подтверждённый ресурс геометрии '{uri}' недоступен"
            ),
        )
    actual_hash = hashlib.sha256(path.read_bytes()).hexdigest()
    expected = matched.get("sha256") or matched.get("checksum")
    if expected and str(expected) != actual_hash:
        raise SweptVolumeError(
            "RESOURCE_CHECKSUM_MISMATCH",
            f"Контрольная сумма ресурса геометрии '{uri}' не совпадает с подтверждённой",
        )
    return {
        "uri": uri,
        "name": str(matched.get("name") or uri),
        "sha256": actual_hash,
        "available": True,
    }


def parse_urdf_model(
    urdf_text: str,
    *,
    resources: Optional[list[dict]] = None,
    resolver: Optional[Any] = None,
) -> dict:
    """Разбирает подтверждённый URDF в кинематические суставы и коллизионные тела."""
    if not str(urdf_text or "").strip():
        raise SweptVolumeError("MISSING_MODEL", "Отсутствует запись URDF подтверждённой модели")
    try:
        root = ET.fromstring(str(urdf_text))
    except ET.ParseError as exc:
        raise SweptVolumeError("INVALID_MODEL", f"Повреждённый URDF модели: {exc}") from exc
    for element in root.iter():
        if "}" in element.tag:
            element.tag = element.tag.split("}", 1)[1]
    links: dict[str, list[dict]] = {}
    for link_element in root.findall("link"):
        link_name = str(link_element.get("name") or "")
        if not link_name:
            continue
        collisions: list[dict] = []
        for index, collision in enumerate(link_element.findall("collision")):
            origin = collision.find("origin")
            xyz = _float_attr(origin, "xyz", "0 0 0")
            rpy = _float_attr(origin, "rpy", "0 0 0")
            geometry = collision.find("geometry")
            if geometry is None:
                continue
            body_name = f"{link_name}:collision:{index}"
            handled = False
            for box in geometry.findall("box"):
                size = _float_attr(box, "size", "0 0 0")
                collisions.append(
                    {
                        "name": body_name,
                        "type": "box",
                        "size": size,
                        "local_transform": _origin_matrix(xyz, rpy),
                    }
                )
                handled = True
            for cylinder in geometry.findall("cylinder"):
                radius = float(cylinder.get("radius", "0"))
                length = float(cylinder.get("length", "0"))
                collisions.append(
                    {
                        "name": body_name,
                        "type": "cylinder",
                        "radius": radius,
                        "length": length,
                        "local_transform": _origin_matrix(xyz, rpy),
                    }
                )
                handled = True
            for sphere in geometry.findall("sphere"):
                radius = float(sphere.get("radius", "0"))
                collisions.append(
                    {
                        "name": body_name,
                        "type": "sphere",
                        "radius": radius,
                        "local_transform": _origin_matrix(xyz, rpy),
                    }
                )
                handled = True
            for mesh in geometry.findall("mesh"):
                filename = str(mesh.get("filename") or "")
                scale = _normalize_scale(mesh.get("scale"))
                path = _resolve_resource_path(filename, resolver)
                identity = _verify_resource_identity(filename, list(resources or []), path)
                suffix = path.suffix.lower()
                if suffix != ".stl":
                    raise SweptVolumeError(
                        "UNSUPPORTED_GEOMETRY",
                        f"Сетка '{filename}' не поддерживается: допустим только замкнутый STL",
                    )
                triangles = _validate_closed_mesh(load_stl_triangles(path), filename)
                collisions.append(
                    {
                        "name": body_name,
                        "type": "mesh",
                        "triangles": triangles,
                        "scale": scale,
                        "local_transform": _origin_matrix(xyz, rpy),
                        "source_uri": filename,
                        "resource": identity,
                    }
                )
                handled = True
            if not handled and list(geometry):
                child_tag = next(iter(list(geometry))).tag
                collisions.append(
                    {
                        "name": body_name,
                        "type": "unsupported",
                        "raw_type": child_tag,
                        "local_transform": _origin_matrix(xyz, rpy),
                    }
                )
        links[link_name] = collisions
    joints: list[dict] = []
    child_links: set[str] = set()
    for joint_element in root.findall("joint"):
        joint_name = str(joint_element.get("name") or "")
        joint_type = str(joint_element.get("type") or "fixed")
        parent = joint_element.find("parent")
        child = joint_element.find("child")
        parent_link = str(parent.get("link") or "") if parent is not None else ""
        child_link = str(child.get("link") or "") if child is not None else ""
        if not parent_link or not child_link:
            continue
        origin = joint_element.find("origin")
        xyz = _float_attr(origin, "xyz", "0 0 0")
        rpy = _float_attr(origin, "rpy", "0 0 0")
        axis_element = joint_element.find("axis")
        axis = _float_attr(axis_element, "xyz", "0 0 1")
        axis_norm = math.sqrt(sum(item * item for item in axis))
        if axis_norm > 0:
            axis = [item / axis_norm for item in axis]
        joints.append(
            {
                "name": joint_name,
                "type": joint_type,
                "parent": parent_link,
                "child": child_link,
                "origin": _origin_matrix(xyz, rpy),
                "axis": axis,
            }
        )
        child_links.add(child_link)
    if not links or not joints:
        raise SweptVolumeError("INVALID_MODEL", "URDF модели не содержит связей и суставов")
    roots = [name for name in links if name not in child_links]
    if len(roots) != 1:
        raise SweptVolumeError(
            "INVALID_MODEL",
            "URDF модели должен иметь единственное корневое звено для расчёта прямой кинематики",
        )
    all_link_names = set(links) | {joint["parent"] for joint in joints} | {joint["child"] for joint in joints}
    for name in all_link_names:
        links.setdefault(name, [])
    return {
        "root": roots[0],
        "links": links,
        "joints": joints,
        "active_joint_names": [
            joint["name"]
            for joint in joints
            if joint["type"] in ("revolute", "continuous")
        ],
    }


def _axis_rotation(axis: list[float], angle: float) -> np.ndarray:
    x, y, z = (float(v) for v in axis)
    c, s = math.cos(angle), math.sin(angle)
    one_c = 1.0 - c
    return np.asarray(
        [
            [c + x * x * one_c, x * y * one_c - z * s, x * z * one_c + y * s],
            [y * x * one_c + z * s, c + y * y * one_c, y * z * one_c - x * s],
            [z * x * one_c - y * s, z * y * one_c + x * s, c + z * z * one_c],
        ],
        dtype=float,
    )


def _joint_value(
    joint_name: str,
    config: list[float],
    *,
    active_names: list[str],
    config_order: list[str],
) -> float:
    if joint_name in config_order:
        index = config_order.index(joint_name)
        if index < len(config):
            return float(config[index])
    if joint_name in active_names:
        index = active_names.index(joint_name)
        if index < len(config):
            return float(config[index])
    try:
        index = int(str(joint_name).replace("joint", "")) - 1
    except ValueError:
        index = -1
    if 0 <= index < len(config):
        return float(config[index])
    raise SweptVolumeError(
        "INVALID_CONFIGURATION",
        f"В конфигурации отсутствует положение сустава '{joint_name}'",
    )


def forward_kinematics(
    model: dict,
    config: list[float],
    *,
    config_order: Optional[list[str]] = None,
) -> tuple[dict[str, np.ndarray], dict[str, bool]]:
    """Прямая кинематика URDF и признаки подвижности звеньев."""
    active_names = list(model.get("active_joint_names") or [])
    order = list(config_order or active_names)
    children: dict[str, list[dict]] = {}
    for joint in model["joints"]:
        children.setdefault(joint["parent"], []).append(joint)
    transforms: dict[str, np.ndarray] = {}
    movable: dict[str, bool] = {}

    def visit(link: str, parent_transform: np.ndarray, path_movable: bool) -> None:
        transforms[link] = parent_transform
        movable[link] = path_movable
        for joint in children.get(link, []):
            local = joint["origin"].copy()
            child_movable = path_movable
            joint_type = joint["type"]
            if joint_type in ("revolute", "continuous"):
                value = _joint_value(joint["name"], config, active_names=active_names, config_order=order)
                rotation = np.eye(4, dtype=float)
                rotation[:3, :3] = _axis_rotation(joint["axis"], value)
                local = local @ rotation
                child_movable = True
            elif joint_type == "fixed":
                pass
            else:
                raise SweptVolumeError(
                    "UNSUPPORTED_GEOMETRY",
                    f"Тип сустава '{joint_type}' не поддерживается для объёма движения",
                )
            visit(joint["child"], parent_transform @ local, child_movable)

    visit(model["root"], np.eye(4, dtype=float), False)
    return transforms, movable


def interpolate_joint_configurations(
    configurations: list[list[float]],
    max_joint_step_rad: float,
    *,
    max_poses: Optional[int] = None,
) -> tuple[list[list[float]], dict]:
    """Линейно разбивает соседние конфигурации по шагу суставов без дублей стыков."""
    step = float(max_joint_step_rad)
    if not math.isfinite(step) or step <= 0.0:
        raise SweptVolumeError(
            "INVALID_SWEPT_VOLUME_SETTINGS",
            "Максимальный шаг суставов должен быть положительным конечным числом",
        )
    if not configurations:
        return [], {
            "input_pose_count": 0,
            "interpolated_pose_count": 0,
            "max_segment_subdivisions": 0,
            "max_joint_step_rad": step,
            "method": "равномерное разбиение суставного интервала по фактической ветви ограниченных суставов",
        }
    result: list[list[float]] = [[float(v) for v in configurations[0]]]
    max_subdivisions = 0
    for start_index in range(len(configurations) - 1):
        start = [float(v) for v in configurations[start_index]]
        end = [float(v) for v in configurations[start_index + 1]]
        if len(start) != len(end):
            raise SweptVolumeError("INVALID_CONFIGURATION", "Размерность соседних конфигураций различается")
        max_delta = max((abs(b - a) for a, b in zip(start, end)), default=0.0)
        subdivisions = max(1, int(math.ceil(max_delta / step - 1e-12)))
        max_subdivisions = max(max_subdivisions, subdivisions)
        for substep in range(1, subdivisions + 1):
            fraction = substep / subdivisions
            config = [
                a + (b - a) * fraction for a, b in zip(start, end)
            ]
            result.append(config)
            if max_poses is not None and len(result) > int(max_poses):
                return [], {
                    "budget_exceeded": True,
                    "prompted_pose_count": len(result),
                    "max_poses": int(max_poses),
                    "input_pose_count": len(configurations),
                    "max_joint_step_rad": step,
                }
    return result, {
        "input_pose_count": len(configurations),
        "interpolated_pose_count": len(result),
        "max_segment_subdivisions": max_subdivisions,
        "max_joint_step_rad": step,
        "method": (
            "для пары соседних конфигураций n=max(1,ceil(max_j|Δq_j|/max_joint_step_rad)); "
            "оба конца включены без повторного учёта стыков"
        ),
    }


def build_kinematic_model(
    model_data: dict,
    *,
    resources: Optional[list[dict]] = None,
    resolver: Optional[Any] = None,
) -> dict:
    """Строит проверенную URDF-модель с подвижными коллизионными телами."""
    urdf_text = model_data.get("urdf")
    if not urdf_text and isinstance(model_data.get("robot"), dict):
        urdf_text = model_data["robot"].get("urdf")
    if not urdf_text:
        raise SweptVolumeError(
            "MISSING_MODEL",
            "Объём движения недоступен: отсутствует подтверждённая модель URDF",
        )
    resource_list = list(resources if resources is not None else (model_data.get("resources") or []))
    parsed = parse_urdf_model(str(urdf_text), resources=resource_list, resolver=resolver)
    config_order = list(model_data.get("joint_names") or parsed["active_joint_names"])
    # Проверяем геометрию всех подвижных звеньев заранее, до растрирования.
    _, movable = forward_kinematics(
        parsed,
        [0.0] * len(parsed["active_joint_names"]),
        config_order=config_order,
    )
    # Переносимый груз (attached payload) исключается из объёма наравне с основанием.
    payload_links = {str(item) for item in (model_data.get("payload_links") or []) if str(item)}
    payload_info = model_data.get("payload")
    if isinstance(payload_info, dict):
        for key in ("link", "link_name", "attached_link", "parent_link"):
            if payload_info.get(key):
                payload_links.add(str(payload_info[key]))
    parent_of: dict[str, str] = {}
    for joint in parsed["joints"]:
        parent_of[joint["child"]] = joint["parent"]
    def _excluded_by_payload(link_name: str) -> bool:
        if not payload_links:
            return False
        current = link_name
        seen: set[str] = set()
        while current and current not in seen:
            if current in payload_links:
                return True
            seen.add(current)
            current = parent_of.get(current, "")
        return False
    bodies: list[dict] = []
    unsupported: list[dict] = []
    for link_name, collisions in parsed["links"].items():
        if not movable.get(link_name, False):
            continue
        if _excluded_by_payload(link_name):
            continue
        for collision in collisions:
            if collision.get("type") == "unsupported":
                unsupported.append(
                    {
                        "name": collision["name"],
                        "type": collision.get("raw_type", ""),
                        "link": link_name,
                    }
                )
                continue
            descriptor = {
                **{key: value for key, value in collision.items() if key not in ("local_transform",)},
                "link": link_name,
                "local_pose": collision["local_transform"],
            }
            # Проверяем корректность тела и замкнутость сетки до вычислений.
            _body_from_descriptor(descriptor)
            bodies.append(descriptor)
    if unsupported:
        descriptions = ", ".join(
            f"{item['name']} ({item['type'] or 'неизвестно'})" for item in unsupported
        )
        raise SweptVolumeError(
            "UNSUPPORTED_GEOMETRY",
            f"Объём движения недоступен: неподдерживаемая геометрия тел: {descriptions}",
        )
    if not bodies:
        raise SweptVolumeError(
            "UNSUPPORTED_GEOMETRY",
            "Объём движения недоступен: у подвижных звеньев нет коллизионной геометрии",
        )
    parsed["config_order"] = config_order
    parsed["bodies"] = bodies
    parsed["model_identity"] = str(
        model_data.get("model_sha256")
        or model_data.get("checksum")
        or hashlib.sha256(str(urdf_text).encode("utf-8")).hexdigest()
    )
    parsed["tool_identity"] = copy.deepcopy(
        model_data.get("tool_identity") or model_data.get("tool") or {}
    )
    parsed["resources"] = copy.deepcopy(resource_list)
    return parsed


def swept_volume_for_configurations(
    model_data: dict,
    configurations: list[list[float]],
    *,
    settings: dict,
    frame_id: str = "world",
    resources: Optional[list[dict]] = None,
    settings_id: str = "",
    resolver: Optional[Any] = None,
) -> dict:
    """Опциональный объём движения по подтверждённой модели и конфигурациям."""
    h = float(settings.get("voxel_size_m", 0.01))
    origin = [float(v) for v in (settings.get("origin_m") or [0.0, 0.0, 0.0])]
    max_step = float(settings.get("max_joint_step_rad", 0.01))
    limits = dict(DEFAULT_LIMITS)
    limits.update(copy.deepcopy(settings.get("limits") or {}))
    started = time.monotonic()
    base_unavailable = {
        "available": False,
        "reason": "",
        "reason_code": "",
        "unit": "м³",
        "value": None,
        "volume_m3": None,
        "voxel_size_m": h,
        "origin_m": origin,
        "frame_id": str(frame_id),
        "fill_rule": (
            "центр ячейки origin + h·(index + 0.5) внутри замкнутого тела; "
            "центр на поверхности занят"
        ),
        "method": (
            "объединение занятых ячеек разреженным множеством целочисленных "
            "индексов, включая отрицательные; V=N·h³"
        ),
        "approximation": "приближённая оценка: проверка центров может терять тонкие элементы",
        "pose_count": 0,
        "interpolated_pose_count": 0,
        "unique_cells": 0,
        "center_checks": 0,
        "limits": limits,
        "parameters": {
            "voxel_size_m": h,
            "origin_m": origin,
            "max_joint_step_rad": max_step,
            "limits": copy.deepcopy(limits),
            "settings_id": settings_id,
            "frame_id": str(frame_id),
            "include_base": False,
            "include_environment": False,
            "include_payload": False,
            "include_tool": True,
            "tool_rule": "фиксированные дочерние звенья подвижной цепи и инструмент учитываются один раз",
        },
        "settings_id": settings_id,
    }
    try:
        model = build_kinematic_model(
            model_data,
            resources=resources,
            resolver=resolver,
        )
    except SweptVolumeError as exc:
        return {
            **base_unavailable,
            "reason": str(exc.message),
            "reason_code": str(exc.code),
            "elapsed_s": time.monotonic() - started,
        }
    config_order = model["config_order"]
    active_names = model["active_joint_names"]
    if configurations:
        for config in configurations:
            if len(config) != len(active_names) and len(config) != len(config_order):
                return {
                    **base_unavailable,
                    "reason": (
                        f"объём движения недоступен: конфигурация содержит {len(config)} "
                        f"суставов вместо {len(active_names)}"
                    ),
                    "reason_code": "invalid_configuration",
                    "elapsed_s": time.monotonic() - started,
                    "model_identity": model["model_identity"],
                    "tool_identity": model["tool_identity"],
                }
    max_poses = int(limits.get("max_poses", DEFAULT_LIMITS["max_poses"]))
    interpolated, interpolation = interpolate_joint_configurations(
        configurations,
        max_step,
        max_poses=max_poses,
    )
    if interpolation.get("budget_exceeded"):
        return {
            **base_unavailable,
            "reason": (
                f"превышен предел числа поз для объёма: требуется больше {max_poses} "
                f"после интерполяции (исходных поз {len(configurations)})"
            ),
            "reason_code": "budget_exceeded",
            "pose_count": int(interpolation.get("prompted_pose_count", max_poses)),
            "interpolated_pose_count": int(interpolation.get("prompted_pose_count", max_poses)),
            "model_identity": model["model_identity"],
            "tool_identity": model["tool_identity"],
            "elapsed_s": time.monotonic() - started,
        }
    bodies = model["bodies"]
    body_objects = [
        _body_from_descriptor(body, default_name=f"body_{index}")
        for index, body in enumerate(bodies)
    ]
    body_by_link: dict[str, list[Body]] = {}
    for body in body_objects:
        body_by_link.setdefault(body.link, []).append(body)
    pose_transforms: list[dict[str, Any]] = []
    try:
        for config in interpolated:
            link_transforms, _ = forward_kinematics(
                model,
                config,
                config_order=config_order,
            )
            pose_transforms.append(link_transforms)
    except SweptVolumeError as exc:
        return {
            **base_unavailable,
            "reason": str(exc.message),
            "reason_code": str(exc.code),
            "model_identity": model["model_identity"],
            "tool_identity": model["tool_identity"],
            "elapsed_s": time.monotonic() - started,
        }
    poses_bodies = [body_objects for _ in pose_transforms]
    result = _voxelize_pose_bodies(
        poses_bodies,
        pose_transforms=pose_transforms,
        voxel_size_m=h,
        origin_m=origin,
        frame_id=frame_id,
        limits=limits,
        include_cells=False,
        deadline_s=started + float(limits.get("max_time_s", DEFAULT_LIMITS["max_time_s"])),
    )
    result.update(
        {
            "model_identity": model["model_identity"],
            "tool_identity": model["tool_identity"],
            "pose_count": len(configurations),
            "interpolated_pose_count": len(interpolated),
            "max_joint_step_rad": max_step,
            "interpolation": interpolation,
            "bodies": [
                {
                    "name": body.name,
                    "link": body.link,
                    "type": body.kind,
                    "source_uri": getattr(body, "source_uri", ""),
                }
                for body in body_objects
            ],
            "grid_id": "grid_" + hashlib.sha256(
                f"{h!r}|{origin!r}|{frame_id}".encode("utf-8")
            ).hexdigest()[:12],
            "settings_id": settings_id,
        }
    )
    result.setdefault("parameters", {}).update(
        {
            "voxel_size_m": h,
            "origin_m": origin,
            "max_joint_step_rad": max_step,
            "limits": copy.deepcopy(limits),
            "settings_id": settings_id,
            "frame_id": str(frame_id),
            "include_base": False,
            "include_environment": False,
            "include_payload": False,
            "include_tool": True,
        }
    )
    if not result.get("available"):
        result.setdefault("pose_count", len(configurations))
        result.setdefault("center_checks", 0)
    result["elapsed_s"] = time.monotonic() - started
    return result


__all__ = [
    "DEFAULT_LIMITS",
    "SweptVolumeError",
    "pose_to_matrix",
    "load_stl_triangles",
    "voxelize_bodies",
    "voxelize_swept",
    "parse_urdf_model",
    "forward_kinematics",
    "interpolate_joint_configurations",
    "build_kinematic_model",
    "swept_volume_for_configurations",
]
