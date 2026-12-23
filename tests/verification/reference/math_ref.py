"""Независимые эталонные расчёты для проверок случаев S, P и E.

Модуль не импортирует продукт и не вызывает его функции. Формулы и
константы фиксируются по `fixtures.yaml` до сверки с результатом продукта.
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any, Dict, Iterable, List, Sequence, Tuple

import yaml


FIXTURES_PATH = Path(__file__).with_name("fixtures.yaml")


def load_fixtures(path: Path = FIXTURES_PATH) -> Dict[str, Any]:
    """Загружает утверждённый снимок оснований и ручных расчётов."""
    return yaml.safe_load(Path(path).read_text(encoding="utf-8"))


def rpy_matrix(roll: float, pitch: float, yaw: float) -> List[List[float]]:
    """Матрица поворота Rz(yaw)·Ry(pitch)·Rx(roll) для осей URDF XYZ."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def axis_angle_matrix(axis: Sequence[float], angle: float) -> List[List[float]]:
    """Матрица поворота вокруг единичной оси по формуле Родрига."""
    x, y, z = [float(v) for v in axis]
    norm = math.sqrt(x * x + y * y + z * z)
    if norm == 0.0:
        raise ValueError("Ось вращения не может быть нулевой.")
    x, y, z = x / norm, y / norm, z / norm
    c, s = math.cos(angle), math.sin(angle)
    t = 1.0 - c
    return [
        [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
        [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
    ]


def mat_mul(a: Sequence[Sequence[float]], b: Sequence[Sequence[float]]) -> List[List[float]]:
    return [
        [sum(float(a[i][k]) * float(b[k][j]) for k in range(3)) for j in range(3)]
        for i in range(3)
    ]


def mat_vec(a: Sequence[Sequence[float]], v: Sequence[float]) -> List[float]:
    return [sum(float(a[i][k]) * float(v[k]) for k in range(3)) for i in range(3)]


def vec_add(a: Sequence[float], b: Sequence[float]) -> List[float]:
    return [float(x) + float(y) for x, y in zip(a, b)]


def vec_sub(a: Sequence[float], b: Sequence[float]) -> List[float]:
    return [float(x) - float(y) for x, y in zip(a, b)]


def vec_norm(v: Sequence[float]) -> float:
    return math.sqrt(sum(float(x) * float(x) for x in v))


def rotation_angle(a: Sequence[Sequence[float]], b: Sequence[Sequence[float]]) -> float:
    """Угол между матрицами поворота через след относительного поворота."""
    product = mat_mul([list(col) for col in zip(*a)], b)
    trace = sum(product[i][i] for i in range(3))
    return math.acos(max(-1.0, min(1.0, (trace - 1.0) / 2.0)))


def quat_mul(a: Sequence[float], b: Sequence[float]) -> List[float]:
    """Произведение кватернионов в порядке [x, y, z, w]."""
    ax, ay, az, aw = [float(v) for v in a]
    bx, by, bz, bw = [float(v) for v in b]
    return [
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    ]


def quat_angle(a: Sequence[float], b: Sequence[float]) -> float:
    """Угол между ориентациями через модуль скалярного произведения."""
    dot = abs(sum(float(x) * float(y) for x, y in zip(a, b)))
    norm = math.sqrt(sum(float(x) ** 2 for x in a)) * math.sqrt(sum(float(x) ** 2 for x in b))
    if norm == 0.0:
        raise ValueError("Нулевой кватернион не задаёт ориентацию.")
    return 2.0 * math.acos(max(-1.0, min(1.0, dot / norm)))


def rot_to_quat(r: Sequence[Sequence[float]]) -> List[float]:
    """Переводит матрицу поворота в кватернион [x, y, z, w]."""
    m = [[float(r[i][j]) for j in range(3)] for i in range(3)]
    trace = m[0][0] + m[1][1] + m[2][2]
    if trace > 0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (m[2][1] - m[1][2]) / s
        y = (m[0][2] - m[2][0]) / s
        z = (m[1][0] - m[0][1]) / s
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2.0
        w = (m[2][1] - m[1][2]) / s
        x = 0.25 * s
        y = (m[0][1] + m[1][0]) / s
        z = (m[0][2] + m[2][0]) / s
    elif m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2.0
        w = (m[0][2] - m[2][0]) / s
        x = (m[0][1] + m[1][0]) / s
        y = 0.25 * s
        z = (m[1][2] + m[2][1]) / s
    else:
        s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2.0
        w = (m[1][0] - m[0][1]) / s
        x = (m[0][2] + m[2][0]) / s
        y = (m[1][2] + m[2][1]) / s
        z = 0.25 * s
    return [x, y, z, w]


def fk_tcp_fixture(q: Sequence[float], fixtures: Dict[str, Any]) -> Tuple[List[List[float]], List[float]]:
    """Независимая кинематика TCP по цепочке из fixtures.yaml."""
    if len(q) != 7:
        raise ValueError("Требуется семь углов суставов.")
    chain = fixtures["planning"]["kinematics_chain"]
    fixed = fixtures["planning"]["tcp_fixed_chain"]
    rotation = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    position = [0.0, 0.0, 0.0]
    idx = 0
    for link in chain:
        origin = rpy_matrix(*[float(v) for v in link["rpy"]])
        position = vec_add(position, mat_vec(rotation, link["xyz"]))
        rotation = mat_mul(rotation, origin)
        joint_rot = axis_angle_matrix(link["axis"], float(q[idx]))
        rotation = mat_mul(rotation, joint_rot)
        idx += 1
    for link in fixed:
        position = vec_add(position, mat_vec(rotation, link["xyz"]))
        rotation = mat_mul(rotation, rpy_matrix(*[float(v) for v in link["rpy"]]))
    return rotation, position


def linear_slope(times: Sequence[float], values: Sequence[float]) -> float:
    """Наклон линейной регрессии по методу наименьших квадратов."""
    n = len(times)
    if n != len(values) or n < 2:
        raise ValueError("Нужно не менее двух пар времени и значения.")
    t_mean = sum(float(t) for t in times) / n
    y_mean = sum(float(y) for y in values) / n
    denom = sum((float(t) - t_mean) ** 2 for t in times)
    if denom == 0.0:
        raise ValueError("Времена должны различаться.")
    return sum((float(t) - t_mean) * (float(y) - y_mean) for t, y in zip(times, values)) / denom


def wilson_interval(successes: int, total: int, z: float = 1.959963984540054) -> Tuple[float, float]:
    """95% интервал Уилсона для доли успехов."""
    if total <= 0:
        raise ValueError("Число испытаний должно быть положительным.")
    p = successes / total
    z2 = z * z
    denom = 1.0 + z2 / total
    center = (p + z2 / (2.0 * total)) / denom
    half = (z * math.sqrt(p * (1.0 - p) / total + z2 / (4.0 * total * total))) / denom
    return center - half, center + half


def sample_mean(values: Sequence[float]) -> float:
    if not values:
        raise ValueError("Пустая выборка не имеет среднего.")
    return sum(float(v) for v in values) / len(values)


def sample_median(values: Sequence[float]) -> float:
    ordered = sorted(float(v) for v in values)
    if not ordered:
        raise ValueError("Пустая выборка не имеет медианы.")
    mid = len(ordered) // 2
    if len(ordered) % 2:
        return ordered[mid]
    return (ordered[mid - 1] + ordered[mid]) / 2.0


def sample_variance(values: Sequence[float]) -> float:
    if len(values) < 2:
        raise ValueError("Для выборочной дисперсии нужно не менее двух значений.")
    mean = sample_mean(values)
    return sum((float(v) - mean) ** 2 for v in values) / (len(values) - 1)


def path_length(points: Sequence[Sequence[float]]) -> float:
    return sum(vec_norm(vec_sub(b, a)) for a, b in zip(points, points[1:]))


def segment_point_distance(point: Sequence[float], start: Sequence[float], end: Sequence[float]) -> float:
    """Расстояние от точки до отрезка в евклидовом пространстве."""
    ab = vec_sub(end, start)
    ap = vec_sub(point, start)
    denom = sum(v * v for v in ab)
    if denom == 0.0:
        return vec_norm(ap)
    t = max(0.0, min(1.0, sum(a * b for a, b in zip(ap, ab)) / denom))
    closest = vec_add(start, [t * v for v in ab])
    return vec_norm(vec_sub(point, closest))


def circle_deviation(points: Sequence[Sequence[float]], center: Sequence[float], radius: float) -> float:
    """Максимальное отклонение точек от окружности в плоскости точек."""
    return max(abs(vec_norm(vec_sub(p, center)) - radius) for p in points) if points else 0.0
